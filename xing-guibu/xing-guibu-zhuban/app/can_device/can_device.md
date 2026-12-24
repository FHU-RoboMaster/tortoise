# can_device

板级 FDCAN 与电机注册入口。编译时由 `BOARD_IS_MAIN` / `BOARD_IS_SLAVE` 选择角色。

## 电机分配

| 板子 | 外设 | 设备 |
| --- | --- | --- |
| 主板 | FDCAN1 | M3508 摩擦轮 ID1、ID2；DM4310 大 pitch ID3 / 反馈 `0x13`（POS_VEL）、小 pitch ID4 / 反馈 `0x14`（MIT） |
| 从板 | FDCAN2 | M3508 底盘 ID1~4；DM4310 拨盘 ID5 / 反馈 `0x15`、YAW ID6 / 反馈 `0x16` |
| 两板 | FDCAN3 | CAN FD 双板通信（`board_comm`，1 ms） |

大 pitch 和拨盘按位置-速度（POS_VEL）模式注册；小 pitch 和 YAW 按 MIT 力矩模式注册，由主板 IMU 双环输出力矩（小 pitch 本地发送、YAW 经 CAN3 下发）。底盘电机按逻辑顺序
`[FL, FR, RL, RR]` 注册为 `ID 1/2/4/3`，方向沿用旧车标定。

## 初始化

```text
can_device_Init()
  ├─ STM32FDCAN_Init(本板电机总线)、STM32FDCAN_Init(FDCAN3)
  ├─ ConfigAcceptAllFilter -> FIFO0
  ├─ dj_motor_bus_init / dm_motor_bus_init
  ├─ dj_motor_init / dm_motor_init 注册本板电机
  ├─ board_comm_init(FDCAN3, 本板角色)
  ├─ STM32FDCAN_Start(电机总线、FDCAN3)
  └─ 安全状态：DJI 全零帧，DM 失能帧
```

上层通过 `can_device_get_friction_left/right/pitch_big/pitch_small`（主板）或
`can_device_get_chassis(index)/trigger/gimbal_yaw`（从板）取得电机对象。
