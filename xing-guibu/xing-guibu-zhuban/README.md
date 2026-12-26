# 星归步兵主板固件说明（`BOARD_IS_MAIN=1`）

本目录为 STM32H723 双板步兵的**主板工程**，与从板工程 [xing-guibu-congban](../xing-guibu-congban) 按硬件分工独立裁剪，共享底层库（`component/`、`tool/`、`arithmetic/`、`bsp/{dwt,bsp_uart,bsp_fdcan,bsp_gpio,log}`、`modules/motor/`、`app/board_comm/`、`app/pid_device/`）需保持双板同步。

## 主板硬件与职责

| 外设 / 总线 | 连接对象 | 模块与任务 |
| --- | --- | --- |
| `FDCAN1` | 左/右 M3508 摩擦轮（ID 1/2）、大 pitch DM4310（ID 3 / MST 0x13，POS_VEL）、小 pitch DM4310（ID 4 / MST 0x14，MIT） | `app/can_device`、`calculate/dr16_calculate/{gimbal,shoot}_control_dr16` |
| `FDCAN3` | CAN FD 双板通信（`0x300` 下发命令，`0x301` 接收从板状态） | `app/board_comm`、`task/board_comm_task`（1 ms） |
| `UART5` | DR16 遥控器接收（离线超时 60 ms，含拨轮范围校验与临界区快照） | `modules/DR16`、`task/dr16_task` |
| `USART2` | DM-IMU-L1 RS485（2 Mbps，GYRO + EULER 交替轮询各 500 Hz） | `modules/dm_imu`、`task/imu_485_task`（1 ms `vTaskDelayUntil`） |
| `USB_OTG_HS` (FS PHY) | 视觉主机 USB CDC 链路（47B 上报 / 29B 接收，20 ms IN 卡死 Abort+Flush 自恢复） | `bsp/bsp_usb`、`modules/vision`、`task/vision_task`（500 Hz） |

### FreeRTOS 任务清单（`Core/Src/freertos.c`）

- `dr16`（Normal）、`imu`（High）、`vision`（BelowNormal）、`gimbal`（High，2 ms）、`chassis`（Normal，2 ms）、`shoot`（Normal，2 ms）、`board_comm`（Normal，1 ms）。
- 堆 `ucHeap[65536]` 位于 `.axi_ram`，Timer Task 栈 `512` words（2 KB）；已实现 `vApplicationStackOverflowHook`、`vApplicationMallocFailedHook` 及任务创建失败停机保护。

## 控制与保护机制

1. **云台与折叠联锁**（`calculate/dr16_calculate/gimbal_control_dr16`）：
   - YAW：主板 IMU 世界角外环 + 世界角速度 PI 内环计算力矩，经 CAN3 `0x300` 下发从板执行；
   - 小 pitch：正常瞄准为 IMU pitch 双环 + 重力/速度前馈 + 软限位；折叠/展开/保持切换为编码器位置-速度环（MIT 力矩）；
   - 大 pitch：固定直立/折叠位点（POS_VEL）；
   - **折叠/展开联锁**：上电首次获取有效反馈若处于非直立位，自动进入 `GIMBAL_FOLD_UNFOLD_WAIT`；进入 `GIMBAL_FOLD_ALIGNING` 回正阶段通过 `BOARD_CMD_FOLD_ALIGN` 标志通知从板仅依赖 YAW 编码器回正，消除 IMU/大 pitch 未就绪导致的回正死锁。
2. **视觉联动**（`task/vision_task`）：
   - 上报角速度已按 roll/pitch 投影到世界系，与云台控制环一致；实时弹速由从板经 CAN3 转发并在裁判系统离线后清零；
   - 接收帧按 `rx_ok_count` 去重（同毫秒不丢帧）；收到 `VISION_RX_MODE_NO_CTRL` 或视觉离线时立即调用 `control_clear_vision_target()` 清除目标与前馈角速度。
3. **发射控制**（`calculate/dr16_calculate/shoot_control_dr16`）：
   - 两路 M3508 摩擦轮速度闭环（`1600 RPM` 连续 10 拍就绪，低于 `1000 RPM` 掉速保护）；右开关视觉档且视觉下发 `VISION_RX_MODE_CTRL_FIRE` 时按连发模式供弹。
4. **CAN3 双板命令帧（`0x300`，1 ms，超时 20 ms / YAW 力矩窗口 8 ms）**：
   - 字段：`vx/vy/wz`、`yaw_rate`、`yaw_torque`、`shoot_mode`、`flags`（`ARMED`、`GIMBAL`、`FRICTION_READY`、`FOLLOW`、`SPIN`、`FOLD_ALIGN`）。

## 装车前必检标定项

- **极性/转向（装车前暂保留原值）**：
  - `app/can_device/can_device.c`：`friction_left` / `friction_right` 的 `reversed`（对置双摩擦轮通常需一路取反）；
  - `calculate/dr16_calculate/chassis_control_dr16/chassis_control.c`：`vx` / `vy` 摇杆符号；
  - `calculate/dr16_calculate/gimbal_control_dr16/gimbal_control.c` 与 `task/vision_task/vision_task.c`：`IMU_YAW_SIGN`、`IMU_PITCH_SIGN`、`YAW_STICK_SIGN`、`YAW_TORQUE_SIGN`、`YAW_FOLLOW_FF_SIGN`、`PITCH_STICK_SIGN`、`PITCH_TORQUE_SIGN`。
- **机械位点与前馈**：`BIG_UPRIGHT_POS_RAD`、`BIG_FOLD_POS_RAD`、`SMALL_FOLD_POS_RAD`、`SMALL_UPRIGHT_POS_RAD`、`PITCH_GRAV_*`、`PITCH_VEL_FF`。
- **正式上场**：在 `Core/Src/main.c` 开启独立看门狗（`IWDG`）并由核心控制任务喂狗。

## 构建

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

`Release` 构建将 `Debug` 替换为 `Release`。
