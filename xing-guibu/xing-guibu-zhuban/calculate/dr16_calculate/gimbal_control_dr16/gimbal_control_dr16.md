# gimbal_control_dr16

> 云台控制计算模块（DR16 遥控器、双板角色区分）

## 概述

云台按硬件固定为双板：

- **主板**：读取 IMU 与遥控器，控制大/小 pitch；YAW 使用 IMU **世界角外环 + 世界角速度 PI 内环**，输出力矩经 CAN3 下发；小 pitch 使用 IMU **pitch 角度外环 + pitch 角速度 PI 内环**，本地输出 MIT 力矩。
- **从板**：接收主板 YAW 力矩，以 DM4310 **MIT 力矩模式**执行；YAW 编码器用于相对角、折叠回正、底盘跟随和主板上失联时的本地关节保持。

大 pitch 仍使用 POS_VEL 固定位点（款立/折叠），小 pitch 和 YAW 使用 MIT。小 pitch 与 IMU 同在主板，无 CAN3 延迟；YAW 反馈留在主板本地，只有执行指令跨 CAN3。

## 电机与传感器

| 机构 | 电机 | 设备 ID | 总线 | 说明 |
| --- | --- | --- | --- | --- |
| 大 pitch | DM4310 | 3 | FDCAN1 | 主板，位置-速度控制（POS_VEL），固定直立/折叠位点 |
| 小 pitch | DM4310 | 4 | FDCAN1 | 主板，MIT 力矩模式；正常瞄准 IMU 双环 + 重力前馈，折叠/保持编码器位置环 |
| YAW | DM4310 | 6 | FDCAN2 | 从板，MIT 力矩模式；主板 IMU 双环输出力矩 |
| IMU | DM-IMU-L1 | - | USART2 RS485 | 主板，同时提供欧拉角和角速度（GYRO+EULER） |

## 小 pitch 正常瞄准控制

```text
手瞄：target_pitch 按摇杆速率积分，target_rate = 摇杆速率
视觉：target_pitch = vision_pitch，target_rate = vision_pitch_vel
外环：e_theta = target_pitch - imu_pitch
      rate_ref = clamp(Kp_theta * e_theta + target_rate, ±rate_max)
内环：e_rate = rate_ref - imu_pitch_rate
      tau = clamp(Kp_w * e_rate + Ki_w * ∫e_rate
                  + tau_gravity(imu_pitch)
                  + Kv * rate_ref, ±tau_max)
      → 经 PITCH_TORQUE_SIGN 映射后写入小 pitch MIT
```

- `imu_pitch_rate` 由体轴 gyro 按 roll 投影（ZYX：θ_dot = q·cosφ − r·sinφ），不是简单取体轴 Y。
- 小 pitch 正常瞄准只在 `gimbal_active`（大 pitch 直立、大小 pitch 在线、IMU 有效、YAW 在线、正常模式）时运行。
- 重力前馈 `τ_gravity = A·cosθ + B·sinθ + C` 使用实测 IMU pitch；`A/B/C` 初值为 0，需按小 pitch 姿态-保持力矩辨识后填写。正常瞄准下超出软限位时只衰减继续压向限位的外推方向，折叠/保持不做该切除。
- 软限位：手动目标增量在 `PITCH_TARGET_MIN_RAD/MAX_RAD` 附近按 `PITCH_SOFT_ZONE_RAD` 线性减速，再 clamp；视觉目标按同一区间 clamp。

## 小 pitch 折叠/展开与保持

折叠/展开不能使用 IMU 角度目标，目标为 DM4310 编码器固定位点：

```text
FOLDING      → SMALL_FOLD_POS_RAD
UNFOLD_WAIT  → SMALL_UPRIGHT_POS_RAD

位置外环：e_pos = target_pos - fb_small.para.pos
          vel_ref = clamp(Kp_pos * e_pos, ±SMALL_FOLD_SPEED_RAD_S)
速度内环：tau_pos = PI_vel(vel_ref - fb_small.para.vel)
总力矩：  tau = tau_pos + PITCH_TORQUE_SIGN * tau_gravity
```

- 全停、遥控离线、IMU/YAW/大 pitch 不满足正常条件时，小 pitch 进入编码器位置保持：目标锁存为当前 `fb_small.para.pos`，用同一位置/速度环 + 重力前馈保持关节，不把重力轴力矩直接置 0。
- 正常→折叠、折叠→正常切换时重置两个 PID；进入保持时锁存当前位置；恢复正常瞄准时目标从当前 IMU pitch 重新建立。
- 折叠位置环输出按编码器/电机方向；重力前馈按 `PITCH_TORQUE_SIGN` 转换到电机方向。
- IMU 失效时，重力前馈角度用编码器近似映射 `SMALL_PITCH_ENC_TO_IMU_SIGN * fb_small.para.pos + SMALL_PITCH_ENC_TO_IMU_OFFSET_RAD`；该映射需要标定。

## 主板控制流程

1. 大/小 pitch 反馈有效后使能 DM4310；大 pitch 使用固定编码器位点 `BIG_UPRIGHT_POS_RAD`/`BIG_FOLD_POS_RAD`；小 pitch 折叠/展开使用 `SMALL_UPRIGHT_POS_RAD`/`SMALL_FOLD_POS_RAD`；
2. 右开关上/中档为正常模式；下档为折叠/收车指令，走 `IDLE / ALIGNING / FOLDING / UNFOLD_WAIT` 四段状态机；
3. 正常激活时 YAW 和小 pitch 分别按 IMU 双环输出 MIT 力矩；YAW 力矩经 CAN3 下发，小 pitch 本地发送；
4. IMU 必须同时具备有效且新鲜的 EULER 与 GYRO；任一项失效则 YAW 失活、力矩置 0，小 pitch 切编码器位置保持，从板切本地保持；
5. 视觉档通过 `control_set_vision_target()` / `control_set_vision_target_ex()` 接收世界系目标角和前馈角速度，100 ms 无更新则保持；
6. 云台失活时（遥控全停、折叠、IMU/电机/链路故障）撤销 `BOARD_CMD_GIMBAL`，主板同时撤销底盘自转前馈。

## 从板

1. 收到 CAN3 0x300 后由任务通知立即执行；读取最近 8 ms 内的 `yaw_torque` 和 `BOARD_CMD_GIMBAL`；
2. 正常路径把主板力矩按硬限幅后以 MIT 模式发给 DM4310；软变化率限制用于模式切换；
3. 主板失联、未激活或 YAW 反馈不可用时切本地编码器 PD 保持关节位置（限力矩）；
4. 向主板回传 YAW 在线状态和归一化到 `±π` 的相对角度；本地提供相对角和关节速度给底盘跟随；
5. YAW 使能/清错由从板管理，状态码异常时停止力矩并重新使能。

## API

| 接口 | 说明 |
| --- | --- |
| `void gimbal_control_init(void)` | 初始化本模块状态、PID 和电机指针 |
| `void Gimbal_Mode(void)` | 周期/事件入口：主板 2 ms 计算 pitch 与 YAW 力矩；从板收帧唤醒执行 YAW 力矩 |
| `void control_set_vision_target(float yaw_rad, float pitch_rad)` | 主板视觉目标接口（角速度前馈为 0） |
| `void control_set_vision_target_ex(float yaw_rad, float pitch_rad, float yaw_rate, float pitch_rate)` | 主板视觉目标角 + 前馈角速度接口 |
| `bool gimbal_control_is_active(void)` | 主板读取云台是否处于激活状态 |
| `float gimbal_control_get_yaw_rate(void)` | 主板读取期望 YAW 世界角速度（物理方向） |
| `float gimbal_control_get_yaw_torque(void)` | 主板读取 YAW 力矩（N·m） |
| `bool gimbal_control_fold_seq_active(void)` | 主板读取折叠/收车时序是否进行中 |
| `bool gimbal_control_get_yaw_angle_rad(float*)` | 从板读取 YAW 相对预设零点的单圈角度 |
| `bool gimbal_control_get_yaw_velocity_rad_s(float*)` | 从板读取 YAW 关节角速度 |
| `bool gimbal_control_is_yaw_online(void)` | 从板读取 YAW 反馈是否在线 |

## 参数位置

- YAW 外环/内环：`YAW_ANGLE_KP`、`YAW_RATE_KP/KI`、`YAW_RATE_INTEGRAL_LIMIT`、`YAW_TORQUE_MAX`、`GIMBAL_YAW_RATE_LIMIT`、`YAW_STICK_RATE`；
- 小 pitch 正常瞄准：`PITCH_ANGLE_KP`、`PITCH_RATE_KP/KI`、`PITCH_RATE_INTEGRAL_LIMIT`、`PITCH_TORQUE_MAX`、`PITCH_STICK_RATE`、`GIMBAL_PITCH_RATE_LIMIT`、`PITCH_SOFT_ZONE_RAD`、`PITCH_TARGET_MIN/MAX_RAD`；
- 小 pitch 前馈：`PITCH_GRAV_COS/SIN/CONST`、`PITCH_GRAV_MAX`、`PITCH_GRAV_MARGIN_RAD`、`PITCH_VEL_FF`；初值为 0，实车辨识后填写；
- 小 pitch 折叠/保持：`SMALL_FOLD_POS_RAD`、`SMALL_UPRIGHT_POS_RAD`、`SMALL_FOLD_SPEED_RAD_S`、`SMALL_UPRIGHT_TOL_RAD`、`SMALL_FOLD_POS_KP`、`SMALL_FOLD_VEL_KP/KI`、`SMALL_FOLD_TORQUE_MAX`、`SMALL_PITCH_ENC_TO_IMU_SIGN/OFFSET_RAD`；
- 大 pitch：`BIG_UPRIGHT_POS_RAD`、`BIG_FOLD_POS_RAD`、`BIG_FOLD_SPEED_RAD_S`、`BIG_FOLD_TOL_RAD`；
- 方向修正：`IMU_YAW_SIGN`、`YAW_STICK_SIGN`、`YAW_TORQUE_SIGN`、`IMU_PITCH_SIGN`、`PITCH_STICK_SIGN`、`PITCH_TORQUE_SIGN`；
- 从板 YAW 保持：`YAW_ZERO_PRESET_RAD`、`YAW_HOLD_KP/KD`、`YAW_HOLD_TORQUE_MAX`、`YAW_TORQUE_HARD_LIMIT`、`YAW_TORQUE_SLEW_NM_PER_S`；
- 小 pitch 正常瞄准使用 IMU 角度/角速度；折叠/保持使用编码器位置/速度。

## 调试日志

Debug 构建下，大 pitch 速度稳定后每 500 ms 输出：

```text
[INFO][大pitch编码器] pos=... state=...
```

YAW 双环激活时每 100 ms 输出：

```text
[INFO][YAW调试] tgt=... act=... rref=... rate=... tau=...
```

小 pitch AIM/FOLD 或云台激活时每 100 ms 输出：

```text
[INFO][PITCH调试] tgt=... act=... rref=... rate=... tau=... enc=... mode=...
```

`mode`：0=HOLD、1=AIM、2=FOLD。`tgt/act` 为小 pitch 目标/实测 IMU pitch（rad），`rref/rate` 为正常瞄准目标/实测 pitch 角速度（rad/s），`tau` 为小 pitch 力矩（N·m），`enc` 为小 pitch 编码器位置。先核对 `act` 与 `rate` 符号一致，再调 `PITCH_TORQUE_SIGN`、`PITCH_RATE_KP/KI`、`PITCH_ANGLE_KP` 和重力前馈。
