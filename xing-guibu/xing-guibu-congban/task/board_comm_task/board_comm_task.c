/**
 * @file board_comm_task.c
 * @brief CAN3 双板命令/状态汇总与发送任务。
 */
#include "board_comm_task.h"

#include "board_comm.h"
#include "board_config.h"
#include "chassis_control.h"
#include "game.h"
#include "gimbal_control.h"
#include "shoot_control.h"

#include "FreeRTOS.h"
#include "main.h"
#include "task.h"

#include <math.h>

void board_comm_task(void *argument) {
  (void)argument;
  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    const uint32_t now = HAL_GetTick();

#ifdef BOARD_IS_MAIN
    chassis_control_command_t chassis = {0};
    chassis_control_get_command(&chassis);

    const bool gimbal_active = gimbal_control_is_active();

    board_comm_command_t command = {0};
    command.vx = chassis.vx;
    command.vy = chassis.vy;
    /* 云台失活（IMU/电机/链路故障或折叠）时撤销自转前馈，避免底盘继续自转。 */
    command.wz = gimbal_active ? chassis.wz : 0.0f;
    command.yaw_rate = gimbal_control_get_yaw_rate();
    command.yaw_torque = gimbal_control_get_yaw_torque();

    command.flags = (uint8_t)((chassis_control_is_armed() ? BOARD_CMD_ARMED
                                                           : 0U) |
                              (gimbal_active ? BOARD_CMD_GIMBAL : 0U) |
                              (shoot_control_friction_ready()
                                   ? BOARD_CMD_FRICTION_READY
                                   : 0U) |
                              ((chassis_control_is_follow() && gimbal_active)
                                   ? BOARD_CMD_FOLLOW
                                   : 0U) |
                              ((chassis_control_is_spin() && gimbal_active)
                                   ? BOARD_CMD_SPIN
                                   : 0U));
    command.shoot_mode = shoot_control_get_mode();
    (void)board_comm_send_command(now, &command);
#else
    board_comm_status_t status = {0};
    float yaw_angle = 0.0f;
    const bool yaw_angle_ok = gimbal_control_get_yaw_angle_rad(&yaw_angle);
    status.flags = (uint8_t)((gimbal_control_is_yaw_online()
                                  ? BOARD_STATUS_YAW_ONLINE
                                  : 0U) |
                             (shoot_control_is_dial_online()
                                  ? BOARD_STATUS_DIAL_ONLINE
                                  : 0U) |
                             (yaw_angle_ok ? BOARD_STATUS_YAW_ANGLE_VALID : 0U));
    status.yaw_angle = yaw_angle_ok ? yaw_angle : 0.0f;
    status.bullet_speed =
        custom_robot_data.judge_data.shoot_data.initial_speed;
    if (!isfinite(status.bullet_speed) || (status.bullet_speed < 0.0f) ||
        (status.bullet_speed > 100.0f)) {
      status.bullet_speed = 0.0f;
    }
    (void)board_comm_send_status(now, &status);
#endif

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BOARD_COMM_PERIOD_MS));
  }
}
