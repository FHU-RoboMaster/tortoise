# 星归步兵从板固件说明（`BOARD_IS_SLAVE=1`）

本目录为 STM32H723 双板步兵的**从板工程**，与主板工程 [xing-guibu-zhuban](../xing-guibu-zhuban) 按硬件分工独立裁剪，共享底层库（`component/`、`tool/`、`arithmetic/`、`bsp/{dwt,bsp_uart,bsp_fdcan,bsp_gpio,log}`、`modules/motor/`、`app/board_comm/`、`app/pid_device/`）需保持双板同步。

## 从板硬件与职责

| 外设 / 总线 | 连接对象 | 模块与任务 |
| --- | --- | --- |
| `FDCAN2` | 底盘四路 M3508（FL/FR/RL/RR = ID 1/2/4/3）、拨盘 DM4310（ID 5 / MST 0x15，POS_VEL）、YAW DM4310（ID 6 / MST 0x16，MIT） | `app/can_device`、`app/chassis`、`calculate/dr16_calculate/*` |
| `FDCAN3` | CAN FD 双板通信（`0x300` 接收主板命令并唤醒云台任务，`0x301` 回传状态） | `app/board_comm`、`task/board_comm_task`（1 ms） |
| `USART10` | 裁判系统协议接收（含帧头 CRC8 预验、变长 `0x0301`、1 字节 `0x0206`、12 字节 `0x0304` 与线程安全弹速读取） | `modules/game`、`task/game_task` |

### FreeRTOS 任务清单（`Core/Src/freertos.c`）

- `game`（Normal）、`gimbal`（High，CAN3 收帧通知唤醒 + 2 ms 兜底）、`chassis`（Normal，2 ms）、`shoot`（Normal，2 ms）、`board_comm`（Normal，1 ms）。
- 堆 `ucHeap[65536]` 位于 `.axi_ram`，Timer Task 栈 `512` words（2 KB）；已实现 `vApplicationStackOverflowHook`、`vApplicationMallocFailedHook` 及任务创建失败停机保护。

## 控制与保护机制

1. **底盘控制**（`calculate/dr16_calculate/chassis_control_dr16`）：
   - 四轮 M3508 麦轮逆解 + 对称基础 PID 参数（`Kp=10, Ki=0.5, Kd=0`）；
   - 跟随环使用本地 YAW 编码器外环 + 速度阻尼 + 可选主板 `yaw_rate` 前馈，小误差三次方软停使用幅值 `fabsf(yaw_angle)` 保证零点双侧均为负反馈；
   - 支持 `BOARD_CMD_FOLD_ALIGN`：折叠回正期间即使主板云台未激活也能仅凭本地 YAW 编码器转动底盘完成回正。
2. **YAW 执行**（`calculate/dr16_calculate/gimbal_control_dr16`）：
   - 正常路径执行主板经 CAN3 下发的 MIT 力矩（8 ms 新鲜度窗口）；使用 DWT 精确步长做力矩斜坡，避免 CAN3 唤醒同毫秒 `dt=0` 冻结；
   - 失联/失活时切回本地编码器位置保持，向主板持续回传归一化单圈相对角 `yaw_angle`。
3. **拨盘发射**（`calculate/dr16_calculate/shoot_control_dr16`）：
   - 直接采用 `dm_motor_ctrl` 展开后的连续多圈位置 `fb_dial.total_pos` 作为控制与下发基准（DM4310 `POS_VEL` 接收 32-bit 连续绝对位置），消除跨 `±12.5 rad`（约 24 发）反转 4 圈风险；
   - 含单发确认、连发 20 ms 节拍、堵转/超时检测与最多 3 次 30° 反拨保护。
4. **CAN3 双板状态帧（`0x301`，1 ms）**：
   - 字段：YAW/拨盘在线标志、`yaw_angle` 有效标志与角度、`bullet_speed`（通过 `Game_IsOnline()` + `Game_GetBulletSpeed()` 安全读取，裁判系统断连超 2 s 自动清零）。

## 装车前必检标定项

- **极性/转向（装车前暂保留原值）**：
  - `app/can_device/can_device.c`：底盘 ID 顺序 `[FL,FR,RL,RR] = {1,2,4,3}` 及 `reversed = {true,false,true,false}`（须与 `chassis_dynamics_inverse` 配套）、拨盘与 YAW 的 `reversed`；
  - `calculate/dr16_calculate/chassis_control_dr16/chassis_control.c`：`CHASSIS_FOLLOW_SIGN`。
- **零点与驱动器参数**：
  - `calculate/dr16_calculate/gimbal_control_dr16/gimbal_control.c`：`YAW_ZERO_PRESET_RAD`（用 DM 上位机读取机械正前方绝对位置后填入）；
  - 确保拨盘 DM4310 驱动器内部 `PMAX` 寄存器与固件 `DM4310_MIT_PMAX (12.5)` 一致，以保证连续多圈展开精确无漂移。
- **正式上场**：在 `Core/Src/main.c` 开启独立看门狗（`IWDG`）并由核心控制任务喂狗。

## 构建

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

`Release` 构建将 `Debug` 替换为 `Release`。
