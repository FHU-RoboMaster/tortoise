/**
 * @file gimbal_control.h
 * @brief 主板云台控制接口（大/小 pitch、IMU 姿态双环、视觉注入、YAW 力矩计算与折叠时序）。
 */
#pragma once

#include "board_config.h"
#include "comp_cmd.h"
#include <stdbool.h>

#ifndef BOARD_IS_MAIN
#error "This gimbal_control.h belongs to the main board (BOARD_IS_MAIN)"
#endif

/** 主板发往 CAN3 的云台一致快照。 */
typedef struct {
  bool active;
  bool fold_seq_active;
  bool fold_aligning;
  float yaw_rate;
  float yaw_torque;
} gimbal_control_comm_state_t;

/** 初始化主板云台控制状态；大/小 pitch 电机已在 can_device 中注册。 */
void gimbal_control_init(void);

/** 2 ms 周期入口：控制大/小 pitch 并计算 YAW 力矩与期望角速度。 */
void Gimbal_Mode(void);

/** 视觉端更新世界系目标角；单位 rad。 */
void control_set_vision_target(float yaw_rad, float pitch_rad);

/** 视觉端更新世界系目标角与前馈角速度；单位 rad、rad/s。 */
void control_set_vision_target_ex(float yaw_rad, float pitch_rad,
                                  float yaw_rate_rad_s,
                                  float pitch_rate_rad_s);

/** 视觉端退出控制（VISION_RX_MODE_NO_CTRL）时立即清除目标与角速度前馈。 */
void control_clear_vision_target(void);

/** 临界区安全读取云台发往 CAN3 的一致快照。 */
void gimbal_control_get_comm_state(gimbal_control_comm_state_t *out);

bool gimbal_control_is_active(void);
float gimbal_control_get_yaw_rate(void);
float gimbal_control_get_yaw_torque(void);
bool gimbal_control_fold_seq_active(void);
bool gimbal_control_fold_aligning(void);
