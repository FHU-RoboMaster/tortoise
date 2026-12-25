/**
 * @file can_device.h
 * @brief 主板 FDCAN 总线与电机注册入口（FDCAN1: 摩擦轮/大pitch/小pitch，FDCAN3: 双板通信）。
 */
#pragma once

#include "board_config.h"
#include "dj_motor_ctrl.h"
#include "dm_motor_ctrl.h"

#ifndef BOARD_IS_MAIN
#error "This can_device.h belongs to the main board (BOARD_IS_MAIN)"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化主板 FDCAN1/FDCAN3、注册摩擦轮及大小 pitch 电机、启动 CAN3 通信并进入安全状态。 */
void can_device_Init(void);

dj_motor_t *can_device_get_friction_left(void);
dj_motor_t *can_device_get_friction_right(void);
motor_t *can_device_get_pitch_big(void);
motor_t *can_device_get_pitch_small(void);

#ifdef __cplusplus
}
#endif
