# shoot_task

发射控制任务，2 ms 周期调用 `Shoot_Mode()`。电机由 `can_device` 在调度器启动前注册。

- **主板**：控制两路摩擦轮速度环并生成发射模式；
- **从板**：控制 DM4310 拨盘的单发/连发。

```c
void shoot_task(void *argument) {
  shoot_control_init();
  shoot_speed_pid_init();
  shoot_status = OK;

  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    Shoot_Mode();
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2U));
  }
}
```

单发状态机依赖 CAN3 的 `FRICTION_READY`、`ARMED` 和 `shoot_mode`；主板根据从板回传的 `DIAL_ONLINE` 决定是否允许发射。
