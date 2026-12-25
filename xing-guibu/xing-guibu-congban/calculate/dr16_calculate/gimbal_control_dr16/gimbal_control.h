/**
 * @file gimbal_control.h
 * @brief 从板云台 YAW 控制接口（接收 CAN3 力矩，执行 DM4310 MIT 力矩与本地关节保持）。
 */
#pragma once

#include "board_config.h"
#include "comp_cmd.h"
#include <stdbool.h>

#ifndef BOARD_IS_SLAVE
#error "This gimbal_control.h belongs to the slave board (BOARD_IS_SLAVE)"
#endif

/** 从板发往 CAN3 的云台 YAW 一致状态快照。 */
typedef struct {
  bool yaw_online;
  bool yaw_angle_valid;
  float yaw_angle_rad;
} gimbal_control_comm_status_t;

/** 初始化从板 YAW 控制状态；电机已在 can_device 中注册。 */
void gimbal_control_init(void);

/** 事件/周期入口：收 CAN3 帧唤醒或 2 ms 兜底执行 YAW MIT 力矩。 */
void Gimbal_Mode(void);

/** 临界区安全读取发往 CAN3 的 YAW 在线状态与单圈相对角。 */
void gimbal_control_get_comm_status(gimbal_control_comm_status_t *out);

/** 读取 YAW 相对预设零点的单圈角度（rad，归一化到 ±π），供底盘跟随/折叠使用。 */
bool gimbal_control_get_yaw_angle_rad(float *angle_rad);

/** 读取 YAW 关节角速度（rad/s），供底盘跟随速度阻尼使用。 */
bool gimbal_control_get_yaw_velocity_rad_s(float *vel);

bool gimbal_control_is_yaw_online(void);
