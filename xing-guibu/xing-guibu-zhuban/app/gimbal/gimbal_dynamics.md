# gimbal_dynamics

云台动力学模块（预留占位）。当前 `gimbal_dynamics.c/.h` 为空文件，规划为两轴云台提供运动学与前馈计算。

规划接入位置：

- 控制计算：`calculate/dr16_calculate/gimbal_control_dr16`（主板控制大/小 pitch，从板控制 YAW）
- 任务入口：`task/gimbal_task`
