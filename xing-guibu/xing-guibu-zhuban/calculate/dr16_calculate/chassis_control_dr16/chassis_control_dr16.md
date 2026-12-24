# chassis_control_dr16

> 底盘控制计算模块（DR16 遥控器、双板角色区分）

## 概述

本模块从 `app/control/control.c` 中拆出，重新回到 `calculate/` 控制计算层。两块板编译同一份源码，通过 `BOARD_IS_MAIN` / `BOARD_IS_SLAVE` 区分职责：

- **主板**：读取 DR16 左摇杆和左开关，生成底盘速度指令 `(vx, vy, wz)`，不直接驱动底盘电机；
- **从板**：通过 CAN3 读取主板速度指令，完成麦克纳姆逆解、四路 M3508 速度闭环和底盘跟随。

电机由 `app/can_device` 在调度器启动前注册，本模块不再负责 CAN 注册。

## 电机配置（从板）

FDCAN2，四路 M3508，控制组 `0x200`：

| 轮位 / 索引 | 设备 ID | 方向取反 |
| --- | :---: | :---: |
| 左前 `FL` (`[0]`) | 1 | 是 |
| 右前 `FR` (`[1]`) | 2 | 否 |
| 左后 `RL` (`[2]`) | 4 | 是 |
| 右后 `RR` (`[3]`) | 3 | 否 |

更换电机或重装底盘后，在 `app/can_device/can_device.c` 中核对 CAN ID 和 `reversed`。

## 坐标系与量纲

`chassis_control_command_t` 为机体坐标系速度，量纲是 **M3508 转子 RPM**（不是 m/s）：

- `+vx` 前进（`+X`）、`+vy` 左移（`+Y`）、`+wz` 俯视**逆时针**；
- 主板生成：`vx = -ch.l.y * CHASSIS_LINEAR_SPEED`、`vy = -ch.l.x * CHASSIS_LINEAR_SPEED`，小陀螺档 `wz = +CHASSIS_SPIN_SPEED`，其余 `wz = 0`。

## 控制流程

1. 主板读 DR16 左开关：中档 = 跟随、下档 = 小陀螺、上档 = 全停、遥控离线/通道非法 = 零速度；只有 `armed && CAN3 链路正常` 时才输出非零速度；
   - 折叠/收车时序进行中（`gimbal_control_fold_seq_active()`）：停固定自转（`wz=0`）、强制跟随，用跟随把 YAW 回正后再收云台；回正/过洞期间仍按左摇杆允许平移；云台回直立后自动恢复原小陀螺/跟随档；
2. 主板把 `(vx, vy, wz)` 与 `ARMED/FOLLOW` 等标志交给 `board_comm_task`（CAN3 `0x300`）；
3. 从板 `Chassis_Mode()` 读取命令，用 `chassis_dynamics_inverse()` 做 `[FL, FR, RL, RR]` 逆解；
4. 跟随：仅当 `ARMED && FOLLOW && GIMBAL` 时计算 `follow_wz = CHASSIS_FOLLOW_SIGN * (CHASSIS_FOLLOW_KP * yaw_angle + CHASSIS_FOLLOW_KFF * command.yaw_rate - CHASSIS_FOLLOW_KD * yaw_vel)`（限幅 `CHASSIS_FOLLOW_MAX`），再与 `command.wz` 相加后一起逆解；`yaw_angle` 来自 `gimbal_control_get_yaw_angle_rad()`，`yaw_vel` 来自 `gimbal_control_get_yaw_velocity_rad_s()`（均为从板本地 DM4310 反馈，归一化到 ±π / rad/s）。方向需实车确认，追错就把 `CHASSIS_FOLLOW_SIGN` 取 −1；
5. 小陀螺：仅当 `ARMED && SPIN` 时，用四轮逻辑轮速 `speed_rpm` 平均值作为反馈、`command.wz` 作为前馈/目标，经 `spin_pid` 得到修正量后叠加到 `wz`；平移项在四轮平均中自然抵消，因此边转边平移不影响自转闭环；
6. 四路 M3508 通过 `app/pid_device` 位置式 PID 速度闭环，`20 ms` 内无反馈视为离线；
7. 未 armed、CAN3 链路丢失、任一电机离线或控制失败时，重置四路 PID 并 `dj_motor_zero_and_flush()` 发全零帧（四轮整体停机）。

## API

| 接口 | 说明 |
| --- | --- |
| `void chassis_control_init(void)` | 初始化本模块状态；电机已在 `can_device` 注册 |
| `void chassis_speed_pid_init(void)` | 从板初始化四路 M3508 速度环 PID；主板为空实现 |
| `void Chassis_Mode(void)` | 2 ms 周期入口，主板生成指令，从板执行控制 |
| `void chassis_control_get_command(chassis_control_command_t*)` | 主板读取最近一次生成的 `(vx, vy, wz)` |
| `bool chassis_control_is_armed(void)` | 主板读取左开关是否处于允许行驶状态 |
| `bool chassis_control_is_follow(void)` | 主板读取是否处于底盘跟随档 |
| `bool chassis_control_is_spin(void)` | 主板读取是否处于小陀螺档 |

## 参数位置

- 速度映射：`CHASSIS_LINEAR_SPEED`、`CHASSIS_SPIN_SPEED`（默认 3000）；
- 跟随：`CHASSIS_FOLLOW_KP`（1200）、`CHASSIS_FOLLOW_KD`（30）、`CHASSIS_FOLLOW_KFF`（900）、`CHASSIS_FOLLOW_SIGN`（1.0）、`CHASSIS_FOLLOW_MAX`（3000）、`CHASSIS_FOLLOW_DEADBAND`（0.01 rad）、`CHASSIS_FOLLOW_SOFT`（0.05 rad）、`CHASSIS_MOTOR_TIMEOUT_MS`（20）；
- 小陀螺：`CHASSIS_SPIN_SPEED`（3000，主板下发的前馈/目标）、`CHASSIS_SPIN_PID_KP`（5）、`CHASSIS_SPIN_PID_KI`（0.5）、`CHASSIS_SPIN_PID_MAX`（1500）、`CHASSIS_SPIN_PID_IMAX`（1000）；
- 统一斜坡：`CHASSIS_WZ_SLEW`（150000 rpm/s，2 ms 一步约 300）；
- 速度环 PID：`chassis_pid_kp={12,8,8,14}`、`chassis_pid_ki={0,0,0,2}`、`chassis_pid_kd={0,0,0,0}`，`MaxOut=12000`、`IntegralLimit=3000`、`Output/Derivative RC=0.0002`（当前四轮增益不对称，属实测调参结果，需按实车确认）。
