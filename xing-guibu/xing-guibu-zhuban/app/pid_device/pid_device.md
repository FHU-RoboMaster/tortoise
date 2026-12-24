# pid_device

统一 DJI 电机的速度环和单圈位置串级环。`app/can_device` 负责电机注册，控制计算模块负责 PID 调参、目标生成和模式切换；本层负责反馈读取、PID 调用、前馈叠加、型号限幅与命令写入。

## 接口

包含 `pid_device.h` 即可调用，不需要同时包含两种底层 PID 头文件。

| 接口 | 用途 |
| --- | --- |
| `pid_device_init(device, motor, algorithm, speed_pid, location_pid)` | 绑定电机和已初始化的 PID 状态；单速度环的 `location_pid` 为 `NULL` |
| `pid_device_control_speed(device, target_rpm, feedforward)` | 速度环控制 |
| `pid_device_control_location(device, target_deg, feedforward, is_optimize)` | 单圈位置环输出目标 RPM，再运行速度环；`is_optimize` 选择最短路径或直接角度控制 |
| `pid_device_reset_multi_turn(device)` | 将当前多圈编码器累计位置设为相对零点（0°） |
| `pid_device_get_multi_turn_deg(device, angle_deg, use_output_shaft)` | 读取相对多圈零点的累计角度（可选转子角度或按型号减速比换算后的输出轴角度） |
| `pid_device_control_multi_location(device, target_deg, feedforward, use_output_shaft)` | 多圈位置串级环，基于 `dj_motor` 累计刻度实现无上限多圈闭环 |

`PID_DEVICE_POSITIONAL` 对应 `PIDInstance` / `PIDInit`；`PID_DEVICE_INCREMENTAL` 对应 `PIDInstance_jie` / `PID_Init_Params_jie`。传入的两个 PID 指针必须与所选算法匹配。公共层不分配或释放实例，也不重置 PID。一个 PID 实例只服务一台电机的一个环，所有对象的生命周期必须覆盖控制过程。

## 当前工程中的使用

| 控制计算模块 | 电机 | 算法 | 控制方式 |
| --- | --- | --- | --- |
| `calculate/.../chassis_control_dr16`（从板） | 4×M3508 | 位置式 | 速度环 |
| `calculate/.../shoot_control_dr16`（主板） | 2×M3508 | 位置式 | 速度环 |
| `calculate/.../gimbal_control_dr16` | DM4310 | 不使用本层 | 大 pitch 使用 DM 位置-速度指令；小 pitch/YAW 使用主板 IMU 双环输出 MIT 力矩 |
| `calculate/.../shoot_control_dr16`（从板拨盘） | DM4310 | 不使用本层 | DM 位置-速度指令，位置目标由内部位置环控制 |

各控制计算模块在 `*_speed_pid_init()` 中静态持有 `PIDInstance` 和 `pid_device_t`，调用 `pid_device_init()` 绑定电机；当前不再提供 `*_get_pid_device()` 或独立 CAN 注册函数。电机由 `app/can_device` 在调度器启动前统一注册。

```c
static PIDInstance pid_speed[2];
static pid_device_t pid_device[2];

PIDInit(&pid_speed[i], 10.0f, 0.0f, 0.0f, 12000.0f, 3000.0f, 0.0f,
        PID_Integral_Limit | PID_Derivative_On_Measurement |
            PID_OutputFilter | PID_DerivativeFilter,
        0.0f, 0.0f, 0.0015f, 0.0015f);
pid_device_init(&pid_device[i], motor[i], PID_DEVICE_POSITIONAL,
                &pid_speed[i], NULL);

const err_t status = pid_device_control_speed(&pid_device[i], 2000.0f, 0.0f);
```

## 单位与行为

- 速度目标与反馈均为**转子 RPM**，使用 `feedback.speed_rpm`，不使用输出轴 `speed_rad_s`。
- 位置目标为**编码器单圈角度，单位度**，使用反馈 `position_deg`。`is_optimize=true` 时，归一化目标并将最短路径误差作为位置环目标、反馈传 0；`false` 时直接将目标和反馈角度传入位置环。
- 位置环输出的 `MaxOut` 单位为 RPM；速度环输出和外部前馈均为电调原始指令。M3508/M2006 是电流指令，GM6020 是电压指令。
- 前馈在速度 PID 输出之后叠加，再按型号限幅：M3508 ±16384、M2006 ±10000、GM6020 ±30000。
- 速度环沿用原来的反馈语义：`dj_motor_get_feedback()` 成功即可计算。位置环额外要求 `feedback.valid`；本层不增加在线超时判断，调用方仍需使用 `dj_motor_is_online()` 等接口判断超时。
- 绑定时不改写电机的 `reversed`，方向仍由电机驱动处理。底盘运动学、前馈来源、遥控器模式及停机路径保留在控制计算模块。

控制接口返回 `err_t`，反馈读取和命令写入错误直接返回；空设备为 `PTR_NULL`，未绑定或不支持的位置环为 `STATE_ERR`，非有限输入为 `ARG_ERR`。参数或反馈检查失败时不写新命令，已有命令不由本层清零。

命令仍通过 `dj_motor_set_command()` 写入组缓存，组内成员本周期写齐才发送。停机继续调用 `dj_motor_zero_and_flush()`。

## 多圈位置控制

以下接口保留给需要 DJI 多圈位置闭环的模块；当前 DM4310 拨盘不使用本层的多圈接口。

| 函数 | 说明 |
| --- | --- |
| `pid_device_reset_multi_turn(device)` | 读取当前 `dj_motor` 累计编码器刻度 `feedback.total_encoder`，将其记录为相对零点；若电机尚无有效反馈返回 `STATE_ERR` 并清空零点标志 |
| `pid_device_get_multi_turn_deg(device, angle_deg, use_output_shaft)` | 查询相对零点的累计角度；`use_output_shaft=true` 时按型号减速比换算输出轴角度 |
| `pid_device_control_multi_location(device, target_deg, feedforward, use_output_shaft)` | 多圈位置串级环；内部将输出轴目标换算为转子目标，再经过位置环和速度环 |

内部零点使用 `feedback.total_encoder` 整数差计算，避免长时运行下的浮点累加漂移。

## 构建

```powershell
cmake --preset Debug
cmake --build --preset Debug --parallel 2
```
