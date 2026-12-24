# Vision (`vision_link`)

视觉主机与云台控制板（`sp_vision_25` 协议）的双向 USB CDC 通信与协议编解码模块。

## 协议格式

当前使用 USB CDC（`hUsbDeviceHS`），所有多字节字段按小端紧凑排列；CRC16 使用 `crc_ref`（反射多项式 `0x8408`、初值 `0xFFFF`、低字节在前）。

- **电控 → 视觉（47 字节 `GimbalToVision`）**：`SP`（2B）+ `mode`（1B：0 空闲 / 1 自瞄 / 2 小符 / 3 大符）+ `q[4]`（16B：`w,x,y,z`）+ `yaw / yaw_vel / pitch / pitch_vel / bullet_speed`（20B `float`）+ `bullet_count`（2B `uint16`）+ `timestamp_us`（4B `uint32`）+ `crc16`（2B）。
- **视觉 → 电控（29 字节 `VisionToGimbal`）**：`SP`（2B）+ `mode`（1B：0 不控 / 1 控不开火 / 2 控并开火）+ `yaw / yaw_vel / yaw_acc / pitch / pitch_vel / pitch_acc`（24B `float`）+ `crc16`（2B）。

## 实现机制

- **TX**：通过 `STM32USB_Write()` 使用 USB CDC IN 发送；打包时自动过滤 `NaN/Inf` 并对四元数归一化。
- **RX**：USB CDC 接收回调写入 `512` 字节软件环形 FIFO；ISR 通过 `SIGNAL_VISION_RAW_READY`（`1u << 12`）唤醒视觉任务。
- **流式解包与恢复**：`Vision_Update()` 在任务上下文逐字节拼帧并做 `Verify_CRC16_Check_Sum()` 校验；CRC 失败时滑动重同步；同时校验 `mode <= 2` 与所有 `float` 为有限值。
- **离线保护**：超过 `VISION_OFFLINE_TIMEOUT_MS`（`500 ms`）未收到合法帧时标记离线并清零指令；外部通过 `Vision_GetSnapshot()` 在临界区读取快照。
- **与 USART10 的分工**：USART10 接裁判系统（`game_task` 在从板），视觉走 USB；不要把 `vision_link` 的传输逻辑绑到 `huart10`。
