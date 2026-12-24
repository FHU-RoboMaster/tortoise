# chassis_control_vt13

> 底盘控制计算模块（VT13 遥控器）

## 状态说明（按当前代码）

本目录**当前未参与编译**：`calculate/CMakeLists.txt` 只编译 `dr16_calculate` 三个模块，VT13 变体仅作保留。且 `chassis_control.c` 仍调用已从 `app/can_device` 移除的 `can_device_get_fdcan2_dj_bus()`；直接启用会编译失败，需先改为通过 `can_device_get_chassis(index)` 取电机、去掉自建 bus 的注册逻辑，并把本模块加入 `calculate/CMakeLists.txt`。

## 概述

麦克纳姆四轮底盘控制，复用 `modules/motor` 的 `dj_motor` 与 `app/chassis/chassis_dynamics` 的逆解。底盘速度量纲为 **M3508 转子 RPM**。

## 电机配置

FDCAN2，四路 M3508，控制组 `0x200`：

| 轮位 / 索引 | 设备 ID | 方向取反 |
| --- | :---: | :---: |
| 左前 `FL` (`[0]`) | 1 | 是 |
| 右前 `FR` (`[1]`) | 2 | 否 |
| 左后 `RL` (`[2]`) | 4 | 是 |
| 右后 `RR` (`[3]`) | 3 | 否 |

与 DR16 变体一致，`reversed=[true,false,true,false]` 与 `chassis_dynamics_inverse()` 配套，**不可全部改成 `false`**。

## 控制流程

1. 遥控器离线（`vt13 == NULL || !vt13->online_`）→ `chassis_stop()` 停底盘；
2. `mode_sw == vt13_CMD_SW_MID` → 正常控制：`vx = -l.y * 3000`、`vy = -l.x * 3000`、`wz = r.x * 3000`；
3. 其他档位 → 停底盘；**当前实现没有小陀螺分支**；
4. 逆解后四路 PID 速度闭环：`kp={12,8,8,14}`、`ki={0,0,0,2}`、`kd=0`，`MaxOut=12000`、`IntegralLimit=3000`、`RC=0.0002`；
5. `torque_ff_current` 来自 `chassis_dynamics_feedforward()`，但从未调用 `chassis_dynamics_set_attitude()`，因此前馈恒为 0；
6. 停机走 `dj_motor_zero_and_flush(bus, DJ_MOTOR_GROUP_200)`。

## 运动学

```
FL = -s·vx - s·vy + wz
FR =  s·vx - s·vy + wz
RL = -s·vx + s·vy + wz
RR =  s·vx + s·vy + wz        (s = √2/2)
```

坐标系 `+X` 前、`+Y` 左、`+wz` 俯视**逆时针**；输出顺序 `[FL, FR, RL, RR]`。本式与 `reversed=[T,F,T,F]` 配套，四轮全不取反时 `vx` 前进会变自转。

## 依赖模块

- `modules/motor/dj_motor`、`app/chassis/chassis_dynamics`、`arithmetic/pid/pid_location`、`modules/vt13`。

## API

| 接口 | 说明 |
| --- | --- |
| `err_t chassis_control_init(void)` | 初始化总线与四路 M3508（**当前引用旧接口，启用前需改造**） |
| `void chassis_speed_pid_init(void)` | 初始化四路速度环 PID |
| `void Chassis_Mode(void)` | 周期入口，按 VT13 在线/档位控制底盘 |
