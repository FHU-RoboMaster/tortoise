# vision_task

视觉 USB CDC 通信任务，只在主板创建。初始化 USB CDC 并绑定 `hUsbDeviceHS`，周期发送 RS485 IMU（DM-IMU-L1）姿态帧，实时解包视觉回传的 29 字节控制帧，并把视觉目标注入云台。

## 任务流程

```c
void vision_task(void *argument) {
  static Vision_t vision_instance;
  err_t status = Vision_Init(&vision_instance, &hUsbDeviceHS);
  vision = &vision_instance;
  vision->thread_alert = xTaskGetCurrentTaskHandle();

  if (status == OK) status = Vision_Start(vision);
  if (status != OK) { VERIFY(status == OK); vTaskDelete(NULL); return; }

  for (;;) {
    /* 未到发送时刻前阻塞等待 RX 通知（收到视觉字节立刻解包）；到点后发送姿态帧。 */
  }
}
```

## 对外接口

| 接口 | 说明 |
| --- | --- |
| `void vision_task(void *argument)` | 视觉通信任务主入口 |
| `Vision_t *vision` | 全局对象指针，云台与发射模块经 `Vision_GetSnapshot(vision, &snap)` 只读读取最新目标快照 |

## 依赖模块

- `modules/vision`（`vision_link.h/.c`）：47 字节打包、29 字节流式解包、CRC16 校验、FIFO 与快照；
- `bsp/bsp_usb` + `USB_DEVICE` + `Middlewares/ST/STM32_USB_Device_Library`：USB CDC 虚拟串口；
- `task/imu_485_task`（`imu_485_device`）：读取 RS485 DM-IMU-L1 姿态与角速度数据；
- `Core/Src/main.c`：`MX_USB_DEVICE_Init()` 在调度器启动前初始化 USB Device；
- `Core/Src/freertos.c`：仅主板创建 vision 线程。

## 注意事项

- 发送周期为 `VISION_TX_PERIOD_MS = 2 ms`（约 500 Hz），视觉离线超时为 `VISION_OFFLINE_TIMEOUT_MS = 500 ms`。
- 采集 RS485 IMU 的四元数（无有效四元数时自动由欧拉角换算）、`yaw / pitch`（已转弧度）和 `gyro[2] / gyro[1]`（rad/s）；`mode` 暂固定为自瞄。
- 视觉目标在收到新帧后调用 `control_set_vision_target_ex()` 注入云台；`VISION_RX_MODE_NO_CTRL` 不更新目标。
- 裁判系统/游戏数据在从板通过 USART10 采集，从板经 CAN3 状态帧转发实时弹速；视觉任务在主板读取并转发到 `GimbalToVision.bullet_speed`，无有效值时为 0。
- RTT 周期状态日志默认关闭（`VISION_STATUS_LOG_ENABLED = 0`）。
