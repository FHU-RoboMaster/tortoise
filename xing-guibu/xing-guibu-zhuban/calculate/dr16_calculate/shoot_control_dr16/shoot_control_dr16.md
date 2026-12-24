# shoot_control_dr16

> 发射机构控制计算模块（DR16 遥控器、双板角色区分）

## 概述

本模块从 `app/control/control.c` 中拆出，重新回到 `calculate/` 控制计算层。发射机构分到两块板：

- **主板**：两路 M3508 摩擦轮速度闭环、就绪判定，并根据遥控器/链路/拨盘状态生成发射模式；
- **从板**：DM4310 拨盘位置-速度控制，单发锁定目标位置，连发按 20 ms 间隔循环单发，并带卡弹反拨。

电机由 `app/can_device` 在调度器启动前注册。主板摩擦轮速度环通过 `app/pid_device` 执行，反馈读取、有限值检查、前馈叠加和 M3508 型号限幅由公共层负责；从板拨盘使用 DM4310 内部位置-速度环，通过 `modules/motor/dm_motor` 发送位置和最大速度，不再需要 `pid_location` 软件 PID。

## 电机配置

| 机构 | 电机 | 设备 ID | 总线 | 控制方式 |
| --- | --- | --- | --- | --- |
| 左摩擦轮 | M3508 | 1 | FDCAN1 | 速度环，主板 |
| 右摩擦轮 | M3508 | 2 | FDCAN1 | 速度环，主板 |
| 拨盘 | DM4310 | 5 | FDCAN2 | 位置-速度模式，从板 |

## 控制流程

### 主板

1. 左开关允许且云台激活时启动两路摩擦轮，目标 2000 RPM；折叠/收车时序（`gimbal_control_fold_seq_active()`）开始即停火；
2. 两轮均达到 1600 RPM 并连续确认 10 拍后置摩擦轮 ready；ready 后任一轮低于 1000 RPM 判定掉速并暂停供弹；
3. 当 `armed && gimbal_active && friction_ready && dial_online` 时，读取 `ch_res` 生成发射模式：
   - 正向：单发（1）；
   - 反向：连发（2）；
   - 其余：停止（0）；
4. 摩擦轮关闭或反馈异常时复位 PID 并发送 `dj_motor_zero_and_flush()` 安全帧。

### 从板

1. 读取 CAN3 的 `shoot_mode`、`FRICTION_READY` 和 `ARMED`；
2. 单发模式先连续确认 5 拍，再锁存 `DIAL_STEP_RAD` 目标位置，由 DM4310 内部位置环驱动；位置误差和转速连续 5 拍满足条件才判到位，超时 1 秒停止；
3. 连发模式在摩擦轮 ready 后，按 `DIAL_CONTINUOUS_DWELL_CYCLES`（20 ms）间隔循环执行单发步进；
4. 卡弹时（位置误差大且实际转速低，或单发超时）进入反拨：反向回抽 DIAL_REVERSE_RAD（30°），保持后恢复；连续 DIAL_REVERSE_MAX_TRIES 次无效则锁定停机；
5. 停止或非激活时保持最后一次有效位置目标，模式切换、反馈丢失、反拨和到位/超时都有状态变化日志。

## API

| 接口 | 说明 |
| --- | --- |
| `void shoot_control_init(void)` | 初始化摩擦轮/拨盘状态 |
| `void shoot_speed_pid_init(void)` | 初始化摩擦轮速度环；拨盘由 DM4310 内部位置环控制，本函数在从板为空实现 |
| `void Shoot_Mode(void)` | 2 ms 周期入口，主板控制摩擦轮和发射模式，从板控制拨盘 |
| `bool shoot_control_friction_ready(void)` | 主板读取摩擦轮就绪状态 |
| `uint8_t shoot_control_get_mode(void)` | 主板读取当前发射模式（0/1/2） |
| `bool shoot_control_is_dial_online(void)` | 从板读取拨盘反馈是否在线 |

## 参数位置

- 摩擦轮：`FRICTION_RPM`、`FRICTION_READY_RPM`、`FRICTION_DROP_RPM`、`FRICTION_READY_CYCLES` 及 PID；
- 拨盘：`DIAL_HOLES`（当前 12 孔，30°/发）、`DIAL_STEP_RAD`、`DIAL_SPEED_RAD_S`、`DIAL_HOLD_SPEED_RAD_S`、`DIAL_CONTINUOUS_DWELL_CYCLES`（20 ms）、确认/稳定拍数、到位误差和超时；
- 拨盘位置-速度模式的最大绝对速度分别为 DIAL_SPEED_RAD_S（运动）和 DIAL_HOLD_SPEED_RAD_S（保持）；
- 反拨：DIAL_REVERSE_RAD（30°）、DIAL_REVERSE_SPEED_RAD_S、回抽超时/保持拍数、DIAL_REVERSE_MAX_TRIES，卡弹判定见 DIAL_JAM_*。
