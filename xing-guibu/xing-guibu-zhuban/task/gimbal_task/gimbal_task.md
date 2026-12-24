# gimbal_task

云台控制任务。电机由 `can_device` 在调度器启动前注册。

- **主板**：2 ms 周期调用 `Gimbal_Mode()`，控制大/小 pitch，运行 YAW IMU 世界角/角速度双环并输出力矩；
- **从板**：由 CAN3 收到主板命令的通知唤醒，立即执行 YAW MIT 力矩；最长 2 ms 超时执行一次本地保持和状态刷新。

```c
void gimbal_task(void *argument) {
  gimbal_control_init();
  gimbal_status = OK;

#ifdef BOARD_IS_SLAVE
  board_comm_set_notify_task(xTaskGetCurrentTaskHandle());
  for (;;) {
    uint32_t notify_value = 0U;
    (void)xTaskNotifyWait(0U, BOARD_COMM_RX_NOTIFY, &notify_value,
                          pdMS_TO_TICKS(2U));
    Gimbal_Mode();
  }
#else
  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    Gimbal_Mode();
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2U));
  }
#endif
}
```

YAW 和小 pitch 使用 DM4310 MIT 力矩模式；大 pitch 仍使用位置-速度（POS_VEL）模式。
小 pitch 正常瞄准使用 IMU pitch 角度/角速度双环 + 重力前馈，折叠/展开/保持使用编码器位置环；从板不再运行 YAW 编码器位置环，编码器只用于相对角、折叠回正、底盘跟随和本地保持。
