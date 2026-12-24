# chassis_task

底盘控制任务，2 ms 周期调用 `Chassis_Mode()`。电机由 `can_device` 在调度器启动前注册。

- **主板**：调用 `Chassis_Mode()` 读取 DR16，生成 `(vx, vy, wz)` 命令供 CAN3 下发；
- **从板**：初始化四路 M3508 速度环 PID，读取 CAN3 命令并执行底盘控制。

```c
void chassis_task(void *argument) {
  chassis_control_init();
  chassis_speed_pid_init();
  chassis_status = OK;

  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    Chassis_Mode();
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2U));
  }
}
```

任务入口在 `Core/Src/freertos.c` 中创建，两块板都会创建该任务。主板只生成 `(vx, vy, wz)` 指令、不运行底盘速度环（`chassis_speed_pid_init()` 为空），逆解与四轮速度环只在从板执行。
