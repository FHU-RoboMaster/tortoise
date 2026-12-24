/**
 * @file can_device.h
 * @brief 板级 FDCAN 总线与电机注册入口。
 */
#pragma once

#include "board_config.h"
#include "dj_motor_ctrl.h"
#include "dm_motor_ctrl.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化本板 FDCAN、注册电机、启动 CAN3 通信并进入安全状态。 */
void can_device_Init(void);

#ifdef BOARD_IS_MAIN
dj_motor_t *can_device_get_friction_left(void);
dj_motor_t *can_device_get_friction_right(void);
motor_t *can_device_get_pitch_big(void);
motor_t *can_device_get_pitch_small(void);
#else
dj_motor_t *can_device_get_chassis(uint8_t index);
motor_t *can_device_get_trigger(void);
motor_t *can_device_get_gimbal_yaw(void);
#endif

#ifdef __cplusplus
}
#endif
