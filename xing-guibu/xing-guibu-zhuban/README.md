# 双板步兵控制说明

两块板使用同一套源码，通过 CMake 宏区分角色：

- 主板：`BOARD_IS_MAIN=1`，遥控、IMU、USB 视觉、摩擦轮、大/小 pitch、YAW 控制（IMU 双环）；
- 从板：`BOARD_IS_SLAVE=1`，底盘、拨盘、YAW 力矩执行、USART10 裁判系统。

## 代码分层

- 设备驱动：`modules/`（DR16、IMU、M3508、DM4310、裁判系统）；
- 控制计算：`calculate/dr16_calculate/`：
  - `chassis_control_dr16`：底盘速度指令、四轮逆解与 M3508 速度环；
  - `gimbal_control_dr16`：大/小 pitch、IMU 姿态闭环、YAW 指令与 YAW 执行；
  - `shoot_control_dr16`：摩擦轮速度环、发射模式和拨盘单发/连发；
- 公共底层：
  - `app/pid_device`：DJI 电机 PID 控制、有限值检查、前馈叠加和型号限幅；
  - `app/chassis/chassis_dynamics`：麦克纳姆逆解与前馈接口；
  - `modules/motor/dm_motor`：DM 位置/速度/位置-速度指令、连续多圈反馈查询和有效反馈判断；
  - `modules/DR16`：遥控协议、在线判定和 `DR16_CommandValid()`；
  - `component/comp_utils`、`tool/convert`、`tool/process`：限幅、角度归一化和通用宏；
- 板级与通信：`app/can_device`（CAN 与电机注册）、`app/board_comm`（CAN3 双板协议）、`modules/vision`（USB CDC 视觉协议）、`task/vision_task`（视觉任务）、`app/vision`（早期占位）；
- 任务调度：`task/`。控制计算由独立的 `chassis_task`、`gimbal_task`、`shoot_task` 以 2 ms 周期调用，`board_comm_task` 以 1 ms 汇总收发 CAN3 帧；`dr16_task`、`imu_485_task`、`vision_task` 只在主板运行，`game_task` 只在从板运行。

`app/control/control.c` 单控制任务已经移除，控制逻辑重新回到 `calculate/` 和独立 task。

## 双板分工

| 控制计算模块 | 主板 | 从板 |
| --- | --- | --- |
| 底盘 | 根据 DR16 生成 `vx/vy/wz` | 读取 CAN3 命令，完成四轮逆解和速度闭环 |
| 云台 | IMU 世界角/角速度双环输出 YAW 力矩；小 pitch IMU pitch 双环/重力前馈；大 pitch 固定位点 | 接收 YAW 力矩，MIT 模式执行；编码器做相对角与本地保持 |
| 发射 | 两路摩擦轮速度环，生成发射模式 | 拨盘位置-速度闭环，单发/连发由从板生成位置目标 |
| 板间通信 | 汇总并发送命令，读取 YAW/拨盘在线状态 | 读取命令，回传 YAW/拨盘在线状态 |

## 控制对象

- YAW：从板 DM4310 MIT 力矩模式，主板用 IMU 世界角外环 + 世界角速度 PI 内环计算力矩后经 CAN3 下发；从板收到后立即执行，非激活时用编码器保持关节；
- 大 pitch：主板 DM4310，保持 POS_VEL，使用固定直立/折叠编码器位点，按编码器位置收起/直立；
- 小 pitch：主板 DM4310，MIT 力矩模式；正常瞄准用 IMU pitch 角度/角速度双环 + 重力前馈 + 软限位，折叠/展开/保持用编码器位置环；
- 摩擦轮：主板两路 M3508 速度闭环；
- 拨盘：从板 DM4310，位置-速度模式；单发给锁存的目标位置，连发按 20 ms 间隔循环单发；
- 底盘：从板四路 M3508 机体坐标系 `vx/vy/wz`（`+wz` 俯视逆时针）速度闭环，不使用 IMU。

大 pitch 和拨盘使用位置-速度（POS_VEL）模式：大 pitch 使用折叠/直立固定位置目标，拨盘单发锁存目标位置、连发按 20 ms 间隔循环单发。小 pitch 与 YAW 使用 MIT 力矩模式：小 pitch 正常瞄准由主板 IMU pitch 角度外环 + 角速度 PI 内环输出力矩，并叠加重力/速度前馈和软限位；折叠/展开/保持由编码器位置环输出力矩，固定位点为 `SMALL_FOLD_POS_RAD`/`SMALL_UPRIGHT_POS_RAD`。YAW 仍由主板 IMU 世界角/角速度双环输出力矩，经 CAN3 每 1 ms 下发，从板收到后立即执行。小 pitch 与 IMU 同板，无 CAN3 延迟；YAW/小 pitch 力矩、角度、重力前馈参数需实车调整，大 pitch/拨盘的电机内部位置环参数需在上位机上按实机调整。

视觉主机通过主板 USB CDC（`hUsbDeviceHS`）接入，协议实现在 `modules/vision/vision_link`，任务在 `task/vision_task`：
- 47 字节 `GimbalToVision` 发送 IMU 姿态、四元数、yaw/pitch 及角速度、弹速、timestamp_us；
- 29 字节 `VisionToGimbal` 接收目标 yaw/pitch、角速度、角加速度和视觉模式；
- 视觉任务收到新目标帧后调用 `control_set_vision_target_ex()` 注入云台；`VISION_RX_MODE_NO_CTRL` 不更新目标；
- 云台视觉档（右开关上）使用该目标，视觉目标 100 ms 无新帧则保持/超时；
- 主板发射控制读取 `Vision_GetSnapshot()`，右开关视觉档且视觉模式为 `VISION_RX_MODE_CTRL_FIRE` 时按连发模式供弹；
- USART10 留给裁判系统，`game_task` 只在从板采集；从板把裁判系统实时弹速写入 CAN3 状态帧，主板视觉任务转发到 `GimbalToVision.bullet_speed`，未收到有效弹速时为 0。

```c
void control_set_vision_target(float yaw_rad, float pitch_rad);
void control_set_vision_target_ex(float yaw_rad, float pitch_rad,
                                  float yaw_rate_rad_s,
                                  float pitch_rate_rad_s);
```

右开关打到视觉档时，视觉端通过该接口提供世界系目标（单位 rad）和可选角速度前馈；100 ms 内没有新目标则保持当前姿态，右摇杆不参与控制。折叠/收车过程中会先通过底盘跟随把 YAW 回正，再收起大、小 pitch（小 pitch 与大 pitch 同步收回，展开时大、小 pitch 都回到各自的固定直立位点）；其它非激活时 YAW 用展开后的编码器位置做本地保持，小 pitch 用编码器位置保持关节。

## 遥控器档位

- 左开关上：全停；底盘、发射关闭，云台保持当前姿态；
- 左开关中：底盘跟随云台 YAW（底盘跟随环使用本地 YAW 编码器外环 + 本地 YAW 电机速度阻尼 + 主板 `yaw_rate` 前馈；YAW 本体由主板 IMU 世界角/角速度双环保持世界朝向）；
- 左开关下：小陀螺（四轮逻辑轮速平均闭环，`command.wz` 作前馈/目标；YAW 由主板 IMU 双环保持世界朝向，从板执行力矩）；
- 右开关上：视觉模式，右摇杆不控制云台；
- 右开关中：无视觉手动模式；
- 右开关下（折叠/收车指令，需左开关在中/下档）：
  - 小陀螺档：先自动切入跟随（停掉固定自转），底盘边转边允许平移，用跟随把 YAW 回正到位（`|yaw| ≤ FOLD_ALIGN_TOL_RAD`=0.05 rad）后再收云台；
  - 跟随档：保持跟随（YAW 已回正），直接收云台；
  - 折叠期间云台失活、摩擦轮停转、拨盘停发；过洞后松开右开关，大、小 pitch 回到展开位（都回到固定的直立位点），两者都到位后再自动切回原来的小陀螺/跟随档；
  - YAW 必须先回正再收云台，否则收云台结构与 YAW 会相撞；
- 左全停优先级最高，右开关的折叠也不会执行；全停期间折叠时序只暂停并保留当前阶段，重新解锁后按当前开关、当前位置与固定位点决定继续折叠还是展开；
- `ch_res` 正向：单发；反向：连发；
- 左摇杆：底盘；右摇杆上下：小 pitch，左右：YAW；
- 折叠/收车全程底盘仍可平移行驶；大、小 pitch 未都回到展开位前不恢复自转与开火。

手册中 S1 是左开关、S2 是右开关；`modules/DR16/dr16.h` 已按手册顺序修正。

## 板间通信

CAN3 使用 CAN FD 标准帧，周期 1 ms，单帧 64 字节（12 字节帧头 + 52 字节负载），链路超时 20 ms；YAW 力矩使用 8 ms 新鲜度窗口：

- 主板 -> 从板 `0x300`：`vx/vy/wz`、`yaw_rate`（期望世界 YAW 角速度，供底盘跟随前馈）、`yaw_torque`（YAW 力矩，N·m）、`armed/gimbal/friction-ready/follow/spin` 标志和发射模式；
- 从板 -> 主板 `0x301`：YAW、拨盘在线标志，YAW 相对角度 `yaw_angle`（供主板折叠前回正判定），以及裁判系统实时弹速 `bullet_speed`（m/s，供主板视觉帧转发）。

任务入口在 `task/board_comm_task`，载荷类型定义在 `app/board_comm/board_comm.h`。

## 保护逻辑

- 遥控通道、IMU 欧拉角、电机反馈、PID 输入输出和板间命令均做有限值检查；
- DM 电机反馈带时间戳，超过 20 ms 不再视为有效；反馈状态位 `state` 为 1 才允许云台/拨盘激活，`>=8`（故障）或意外失能时停止控制并按 100 ms 间隔限速清错、重新使能，恢复期间保持禁用；
- 底盘、摩擦轮速度环通过 `app/pid_device` 使用位置式 PID，带输出低通、微分先行/微分滤波、
  积分限幅与条件抗饱和；拨盘位置由 DM4310 内部位置-速度环闭环；YAW 由主板 IMU 世界角/世界角速度双环输出 MIT 力矩，从板执行并做本地保持；小 pitch 正常瞄准由主板 IMU pitch 双环/重力前馈输出 MIT 力矩，折叠/展开/保持用编码器位置环；
- 摩擦轮 1600 RPM 连续 10 拍后才置 ready，ready 后低于 1000 RPM 判定掉速并暂停供弹；
- 拨盘单发先连续确认 5 拍，再锁存目标；偏差 1°、转速 0.4 rad/s 连续 5 拍才判到位；连发按 20 ms 间隔循环单发；
- 拨盘位置误差大且实际转速长期低于 1 rad/s，或单发 1 秒超时，判定卡弹：先反向回抽 30°、保持 50 ms；连续 3 次无效则锁定停机，需松开扳机复位；
- 停机统一走 `dj_motor_zero_and_flush()`，CAN3、遥控、IMU、电机反馈、摩擦轮、单发和停机错误都有状态变化日志。

## 上电与标定

1. YAW 零点使用固定预设 `YAW_ZERO_PRESET_RAD`（默认 0.0，当前为预估值），代码不再从上电位置自动取零点；实车标定时用 DM 上位机读取机械正前方对应的 DM4310 绝对位置，替换该预设值。未标定前，底盘跟随和折叠前 YAW 回正的零点会偏；大、小 pitch 都使用各自的固定直立/折叠两个编码器位点（见下）；
2. YAW 和小 pitch 电机使用 MIT 力矩模式；大 pitch、拨盘使用位置-速度（POS_VEL）模式；
3. 检查各控制计算模块顶部的参数：
   - `gimbal_control.c`：`BIG_UPRIGHT_POS_RAD`、`BIG_FOLD_POS_RAD` 现在为预估值，调试时填入大 pitch 直立/折叠两态的真实编码器值（DM4310 绝对位置）；Debug 构建下大 pitch 稳定时每 500 ms 会通过 RTT 打印 `[INFO][大pitch编码器] pos=... state=...`，可据此读取两个位点；`SMALL_FOLD_POS_RAD`、`SMALL_UPRIGHT_POS_RAD` 现在为预估值，调试时填入小 pitch 折叠/直立两态的真实编码器值；YAW 零点 `YAW_ZERO_PRESET_RAD` 默认 0.0、当前为预估值，实车用 DM 上位机读取机械正前方对应的绝对位置后替换。YAW 双环参数 `YAW_ANGLE_KP`、`YAW_RATE_KP/KI`、`YAW_RATE_INTEGRAL_LIMIT`、`YAW_TORQUE_MAX`、`GIMBAL_YAW_RATE_LIMIT` 需实车调整；小 pitch 正常瞄准参数 `PITCH_ANGLE_KP`、`PITCH_RATE_KP/KI`、`PITCH_RATE_INTEGRAL_LIMIT`、`PITCH_TORQUE_MAX`、`PITCH_STICK_RATE`、`GIMBAL_PITCH_RATE_LIMIT`、`PITCH_SOFT_ZONE_RAD` 需实车调整；重力/速度前馈 `PITCH_GRAV_COS/SIN/CONST`、`PITCH_GRAV_MAX`、`PITCH_GRAV_MARGIN_RAD`、`PITCH_VEL_FF` 初值为 0，需按小 pitch 姿态-保持力矩辨识后填入；折叠/保持参数 `SMALL_FOLD_POS_KP`、`SMALL_FOLD_VEL_KP/KI`、`SMALL_FOLD_TORQUE_MAX`、`SMALL_FOLD_SPEED_RAD_S` 需调整；`SMALL_PITCH_ENC_TO_IMU_SIGN/OFFSET_RAD` 用于 IMU 失效时的编码器->pitch 重力近似标定；`YAW_TORQUE_SIGN`、`PITCH_TORQUE_SIGN` 修正电机输出方向，`YAW_STICK_SIGN`、`PITCH_STICK_SIGN` 修正摇杆方向，`IMU_YAW_SIGN`、`IMU_PITCH_SIGN` 修正 IMU 轴向；`PITCH_TARGET_MIN_RAD/MAX_RAD` 是软件俯仰限位；
   - `chassis_control.c`：`CHASSIS_FOLLOW_SIGN`、`CHASSIS_FOLLOW_KP`、`CHASSIS_FOLLOW_MAX` 修正底盘跟随方向、速度和限幅；
   - `app/can_device/can_device.c`：核对底盘 ID 顺序 `[FL,FR,RL,RR] = 1,2,4,3` 和电机 `reversed`；
   - `shoot_control.c`：摩擦轮目标/就绪/掉速阈值、拨盘步距、单发确认拍数和到位阈值。

## 构建

```powershell
cmake --preset Debug
cmake --build --preset Debug --parallel 2
```

`Debug` 和 `Release` 均可在主板/从板两份目录中编译。两份目录只有 `CMakeLists.txt` 的角色宏不同，修改控制逻辑时注意同步。
