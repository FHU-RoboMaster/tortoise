/**
 * @file gimbal_control.h
 * @brief 云台控制接口（DR16 遥控器，双板角色区分）。
 */
#pragma once

#include "board_config.h"
#include "comp_cmd.h"
#include <stdbool.h>

/** 初始化云台控制状态；电机已在 can_device 中注册。 */
void gimbal_control_init(void);

/** 周期/事件入口：主板 2 ms 计算 pitch 与 YAW 力矩；从板收帧唤醒并执行 YAW 力矩。 */
void Gimbal_Mode(void);

#ifdef BOARD_IS_MAIN
/** 视觉端更新世界系目标角；单位 rad。 */
void control_set_vision_target(float yaw_rad, float pitch_rad);

/** 视觉端更新世界系目标角与前馈角速度；单位 rad、rad/s。 */
void control_set_vision_target_ex(float yaw_rad, float pitch_rad,
                                  float yaw_rate_rad_s,
                                  float pitch_rate_rad_s);

bool gimbal_control_is_active(void);
/** 主板 IMU 计算的期望 YAW 世界角速度（rad/s，物理方向），供底盘跟随前馈。 */
float gimbal_control_get_yaw_rate(void);
/** 主板 YAW 世界角速度内环输出力矩（N·m）；非激活时为 0。 */
float gimbal_control_get_yaw_torque(void);
/** 折叠/收车时序是否进行中（回正/收云台/展开等待）；底盘据此停自转并强制跟随。 */
bool gimbal_control_fold_seq_active(void);
#endif

#ifdef BOARD_IS_SLAVE
/** 读取 YAW 相对预设零点的单圈角度（rad，归一化到 ±π），供底盘跟随/折叠使用。 */
bool gimbal_control_get_yaw_angle_rad(float *angle_rad);
/** 读取 YAW 关节角速度（rad/s），供底盘跟随速度阻尼使用。 */
bool gimbal_control_get_yaw_velocity_rad_s(float *vel);
bool gimbal_control_is_yaw_online(void);
#endif
