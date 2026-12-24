# Motor

本目录包含 DJI 与 DM 电机协议层。实现按子目录组织：

- `dj_motor/dj_motor_def.h`、`dj_motor/dj_motor_drv.h/.c`、
  `dj_motor/dj_motor_ctrl.h/.c`
- `dm_motor/dm_motor_def.h`、`dm_motor/dm_motor_drv.h/.c`、
  `dm_motor/dm_motor_ctrl.h/.c`

FDCAN BSP 只传输完整帧并广播订阅者；两类协议保持独立的注册表、编解码和状态机。

DM MIT 模式量化直接使用 `tool/convert` 的 `float_to_uint` / `uint_to_float`；
位置-速度（POS_VEL）模式直接发送 float32 的目标位置和最大绝对速度，纯速度（SPD）模式直接发送 float32 速度目标。
`convert` 是纯线性映射，不做非有限值检查和越界钳位；控制计算模块在调用 DM 指令前保证目标为有限值并完成限幅。DM 反馈会把跨过 `±PMAX` 的 16 bit 位置展开为连续 `total_pos`，供多圈控制使用。

## DJ 实例化 API（写齐再发）

应用层只包含 `dj_motor_ctrl.h`。调用方静态持有：

- `dj_motor_bus_t`：每条 `STM32FDCAN_t` 一条总线，`bus_init` 注册 1 个 RX 订阅；
- `dj_motor_t`：每个电机一个实例，`dj_motor_init` 推导路由并挂入控制组。

| 电机 | 设备 ID | 反馈 ID | 控制组 | 帧槽位 | 指令限幅 |
| --- | ---: | ---: | ---: | ---: | ---: |
| M3508/C620 | 1–4 | `0x200 + ID` | `0x200` | `ID - 1` | ±16384 |
| M3508/C620 | 5–8 | `0x200 + ID` | `0x1FF` | `ID - 5` | ±16384 |
| M2006/C610 | 1–4 | `0x200 + ID` | `0x200` | `ID - 1` | ±10000 |
| M2006/C610 | 5–8 | `0x200 + ID` | `0x1FF` | `ID - 5` | ±10000 |
| GM6020 | 1–4 | `0x204 + ID` | `0x1FF` | `ID - 1` | ±30000 |
| GM6020 | 5–7 | `0x204 + ID` | `0x2FF` | `ID - 5` | ±30000 |

### 发送语义

- `dj_motor_set_command`：限幅、可选反向，写入组 `tx_buff` 与 `pending_mask`；
  当 `pending_mask == group_mask` 时自动打包 8 字节大端帧并 `STM32FDCAN_SendStd`。
- 半写不发：组内未全部写过本轮命令时不发送。
- 发送失败：`pending` 保留，返回 BSP 错误码。
- `dj_motor_force_flush_group`：不要求写齐，按当前缓存立即发送。
- `dj_motor_zero_and_flush`：**安全停机唯一推荐路径**，清零已注册槽并立即发零帧。

### 公共接口

- `dj_motor_bus_init(bus, can)`
- `dj_motor_init(motor, bus, type, device_id, reversed)`
- `dj_motor_set_command(motor, command)`
- `dj_motor_force_flush_group(bus, group)`
- `dj_motor_zero_and_flush(bus, group)`
- `dj_motor_get_feedback(motor, feedback)`
- `dj_motor_is_online(motor, now, timeout)`

同 bus 禁止重复反馈 ID 与 `(group, slot)`；跨 bus 可复用设备 ID。
ISR 只解码原始整数与时间戳；任务侧 `get_feedback` 做方向与物理量换算。

## DM

DM 使用 `dm_motor_bus_t` 注册表：`dm_motor_bus_init()` 订阅总线 RX，
`dm_motor_init(motor, bus, can_id, mst_id, mode, reversed)` 注册对象，
反馈按 `mst_id` 路由。DM4310 默认使用出厂反馈映射范围 12.5 rad / 30 rad/s /
10 N·m；注册后不自动使能，控制层确认安全后再使能。当前工程大 pitch 和拨盘使用
`pos_mode`（位置-速度模式），其 `v_des` 是运动过程的最大绝对速度，位置环由电机内部完成；小 pitch 和 YAW 使用 `mit_mode`（MIT 力矩模式，Kp=Kd=0，仅发 Tref），由主板 IMU 双环输出力矩。

公共接口：

- `dm_motor_get_feedback(motor, feedback)`：读取反馈快照，`total_pos` 为展开后的连续位置；
- `dm_motor_get_valid_feedback(motor, feedback, now, timeout)`：要求 `valid`、未超过时间窗口且位置/速度/扭矩/连续位置均为有限值；只描述反馈是否新鲜合法，不包含电机使能状态；
- `dm_motor_set_pos_vel(motor, pos, vel)`：位置-速度模式的目标位置与最大绝对速度，返回发送结果；
- `dm_motor_set_vel(motor, vel)`：纯速度模式的目标速度，返回发送结果；
- `dm_motor_set_mit_torque(motor, torque)`：MIT 力矩模式仅下发 Tref（pos/vel/kp/kd 置 0），返回发送结果；
- `dm_motor_is_online(motor, now, timeout)`：反馈在线判断；
- `dm_motor_is_enabled(motor)`：读取反馈状态位，判断是否为使能态（`state == 1`）；
- `dm_motor_ensure_enabled(motor, now, retry_ms)`：按 `state` 做限速恢复：故障态发清错、未使能态发使能，同一电机两次恢复帧至少间隔 `retry_ms`，返回当前是否已确认使能；
- `dm_motor_get_tx_stats(motor, ok, fail)`：读取控制/特殊帧累计发送成功与失败次数；
- `dm_motor_enable()` / `dm_motor_disable()` / `dm_motor_clear_err()`：使能/失能/清错，均返回发送结果；`dm_motor_ctrl_send()` 发送当前控制目标。

反馈 `state` 码按 DM4310 协议：`0` 未使能、`1` 使能、`8` 及以上为过压/欠压/过流/过温/通信丢失等故障。控制层应以 `dm_motor_is_enabled()` 作为“电机可用”的门控，并在故障或意外失能时通过 `dm_motor_ensure_enabled()` 限速重试；只用 `dm_motor_is_online()` 只能判断“是否收到反馈”，不能判断电机是否受控。

## 初始化顺序

对象初始化 → 过滤器 → `dj_motor_bus_init` / `dm_motor_bus_init` →
`dj_motor_init` / `dm_motor_init` → CAN 启动 → DJI 零帧、DM 失能帧。

## 验证

```powershell
cmake -P modules/motor/dj_motor/tests/check_layout.cmake

cmake --preset Debug
cmake --build --preset Debug --clean-first --parallel 2
```

干净构建应生成 `dj_motor_drv.c.obj`、`dj_motor_ctrl.c.obj`，不生成旧
`dj_motor.c.obj`。
