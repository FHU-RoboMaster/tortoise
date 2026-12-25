/**
 * @file board_comm_task.c
 * @brief 主板 CAN3 命令汇总与发送任务。
 */
#include "board_comm_task.h"

#include "board_comm.h"
#include "board_config.h"
#include "chassis_control.h"
#include "gimbal_control.h"
#include "shoot_control.h"

#include "FreeRTOS.h"
#include "main.h"
#include "task.h"

#ifndef BOARD_IS_MAIN
#error "This board_comm_task.c belongs to the main board (BOARD_IS_MAIN)"
#endif

void board_comm_task(void *argument) {
  (void)argument;
  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    const uint32_t now = HAL_GetTick();

    chassis_control_state_t chassis = {0};
    chassis_control_get_state(&chassis);

    gimbal_control_comm_state_t gimbal = {0};
    gimbal_control_get_comm_state(&gimbal);

    shoot_control_comm_state_t shoot = {0};
    shoot_control_get_comm_state(&shoot);

    board_comm_command_t command = {0};
    command.vx = chassis.command.vx;
    command.vy = chassis.command.vy;
    /* 云台失活（IMU/电机/链路故障或折叠）时撤销自转前馈，避免底盘继续自转。 */
    command.wz = gimbal.active ? chassis.command.wz : 0.0f;
    command.yaw_rate = gimbal.yaw_rate;
    command.yaw_torque = gimbal.yaw_torque;

    command.flags = (uint8_t)(
        (chassis.armed ? BOARD_CMD_ARMED : 0U) |
        (gimbal.active ? BOARD_CMD_GIMBAL : 0U) |
        (shoot.friction_ready ? BOARD_CMD_FRICTION_READY : 0U) |
        ((chassis.follow && gimbal.active) ? BOARD_CMD_FOLLOW : 0U) |
        ((chassis.spin && gimbal.active) ? BOARD_CMD_SPIN : 0U) |
        (gimbal.fold_aligning ? BOARD_CMD_FOLD_ALIGN : 0U));
    command.shoot_mode = shoot.mode;
    (void)board_comm_send_command(now, &command);

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BOARD_COMM_PERIOD_MS));
  }
}
