# chassis_dynamics

底盘运动学与动力学模块：实现四轮麦克纳姆**全向运动学逆解**及**姿态重力前馈补偿**，为纯数学实现，不直接访问电机或遥控协议。

> 当前 `calculate/dr16_calculate/chassis_control_dr16` 的从板分支使用本模块的 `chassis_dynamics_inverse()` 完成四轮逆解。当前双板结构中底盘位于从板、没有 IMU，因此 `chassis_dynamics_set_attitude()` / `chassis_dynamics_feedforward()` 接口保留但从未被调用，前馈输出恒为 0。

## 物理参数

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `G` | `20.0f` | 车重等效系数，用于计算重力补偿力矩 |
| `R` | `0.076f` | 麦克纳姆轮有效半径 (m) |
| `K` | `1000.0f` | 力到电机输出的转换系数 |

## 1. 麦克纳姆轮运动学逆解

```c
#include "chassis_dynamics.h"

float wheel_speed[CHASSIS_DYNAMICS_WHEEL_COUNT];
chassis_dynamics_inverse(vx, vy, wz, wheel_speed);
```

- **坐标系**：`+X` 前、`+Y` 左、`+Z` 上；`+wz` 为俯视**逆时针**，与 `chassis_control.h` 中 `chassis_control_command_t` 的定义一致（此前部分注释误写为“顺时针”，以本节为准）。
- **输出顺序**：固定 `[FL, FR, RL, RR]`。
- **逆解公式**（`s = √2/2`）：
  - `FL = -s·vx - s·vy + wz`
  - `FR =  s·vx - s·vy + wz`
  - `RL = -s·vx + s·vy + wz`
  - `RR =  s·vx + s·vy + wz`

### 与电机 `reversed` 的配套关系（重要）

左右麦轮镜像安装，本逆解按“左轮取反”的形式写出，**必须与 `dj_motor_init()` 的 `reversed=[true,false,true,false]`（FL/FR/RL/RR）配套使用**（见 `app/can_device/can_device.c`）。代入后：

| 输入 | FL | FR | RL | RR | 效果 |
| --- | ---: | ---: | ---: | ---: | --- |
| 纯 vx（前进） | + | + | + | + | 前进 |
| 纯 vy（横移） | + | − | − | + | 横移 |
| 纯 wz（自转） | − | + | − | + | 俯视逆时针 |

若四轮 `reversed` 全为 `false`，`vx` 前进会退化为原地自转。另：`wz` 的系数固定为 1，是经验标定值，未按半轮距/轴距做物理换算，换车或改轮距后需重新标定旋转力度。

## 2. 姿态重力前馈补偿

```c
void chassis_dynamics_set_attitude(yaw, pitch, roll, motor_yaw, motor_pitch);
chassis_dynamics_feedforward(feedforward_current);
```

- 实际俯仰角 = 测量俯仰角 − 机械俯仰偏移角（`motor_pitch`）。
- 按横滚、俯仰的 `sin` 分量计算四轮重力前馈电流，顺序 `[FL, FR, RL, RR]`，叠加至速度环 PID 输出。
- 未调用 `chassis_dynamics_set_attitude()` 时姿态角恒为 0，前馈输出为 0；当前工程未调用，因此前馈实际不生效。
