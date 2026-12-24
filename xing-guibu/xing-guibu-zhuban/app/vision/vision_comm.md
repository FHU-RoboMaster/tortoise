# vision_comm

早期视觉通信接口占位。当前实际视觉实现已拆分为：

- `modules/vision/vision_link.c/.h`：USB CDC 协议编解码、FIFO、快照；
- `task/vision_task/vision_task.c/.h`：视觉任务与云台目标注入；
- `bsp/bsp_usb`、`USB_DEVICE`、`Middlewares/ST/STM32_USB_Device_Library`：USB CDC 底层。

`vision_comm_init/is_ready/send` 仍保留但不再作为视觉主路径；新代码请使用 `vision_task.h` / `vision_link.h`。
