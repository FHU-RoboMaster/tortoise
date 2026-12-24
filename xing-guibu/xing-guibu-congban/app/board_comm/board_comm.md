# board_comm

CAN3 双板通信，使用 CAN FD、11 bit 标准帧、64 字节、1 ms 周期，协议版本 3。

| 方向 | 标准帧 ID |
| --- | --- |
| 主板 -> 从板 | `0x300` |
| 从板 -> 主板 | `0x301` |

帧头 12 字节：`magic(1)`、`version(1)`、`src_role(1)`、`flags(1)`、`seq(2)`、`payload_len(2)`、`uptime_ms(4)`；其后为 52 字节负载。

载荷类型和标志定义在 `board_comm.h`：

- `board_comm_command_t`：`vx/vy/wz`、`yaw_rate`（期望世界 YAW 角速度，供底盘跟随前馈）、`yaw_torque`（YAW MIT 力矩，N·m）、`armed/gimbal/friction-ready/follow/spin` 标志、`shoot_mode`（主板 -> 从板）；
- `board_comm_status_t`：YAW、拨盘在线标志，从板 YAW 相对角度 `yaw_angle`（rad，`YAW_ANGLE_VALID` 有效位；供主板折叠前回正判定），以及从板裁判系统实时弹速 `bullet_speed`（m/s；供主板视觉姿态帧转发）（从板 -> 主板）。

`board_comm_task` 每 1 ms 汇总各控制计算模块的结果并发送；控制计算模块通过 `board_comm_get_command()` / `board_comm_get_status()` 读取对板数据。链路超时 20 ms；YAW 力矩另用 `board_comm_get_command_recent()` 的 8 ms 新鲜度窗口。从板接收回调会通知云台任务立即执行 YAW 力矩。
