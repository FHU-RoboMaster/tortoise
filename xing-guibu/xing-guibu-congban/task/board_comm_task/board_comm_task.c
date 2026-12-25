/**
 * @file board_comm_task.c
 * @brief 从板 CAN3 状态汇总与发送任务。
 */
#include "board_comm_task.h"

#include "board_comm.h"
#include "board_config.h"
#include "game.h"
#include "gimbal_control.h"
#include "shoot_control.h"

#include "FreeRTOS.h"
#include "main.h"
#include "task.h"

#include <math.h>

#ifndef BOARD_IS_SLAVE
#error "This board_comm_task.c belongs to the slave board (BOARD_IS_SLAVE)"
#endif

/* 裁判系统链路在线判定窗口（ms）；超期未收到任何合法帧则清零上报弹速。 */
#define BOARD_COMM_GAME_ONLINE_TIMEOUT_MS (2000U)

void board_comm_task(void *argument) {
  (void)argument;
  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    const uint32_t now = HAL_GetTick();

    gimbal_control_comm_status_t yaw_status = {0};
    gimbal_control_get_comm_status(&yaw_status);

    board_comm_status_t status = {0};
    status.flags = (uint8_t)(
        (yaw_status.yaw_online ? BOARD_STATUS_YAW_ONLINE : 0U) |
        (shoot_control_is_dial_online() ? BOARD_STATUS_DIAL_ONLINE : 0U) |
        (yaw_status.yaw_angle_valid ? BOARD_STATUS_YAW_ANGLE_VALID : 0U));
    status.yaw_angle =
        yaw_status.yaw_angle_valid ? yaw_status.yaw_angle_rad : 0.0f;

    float bullet_speed = 0.0f;
    if (Game_IsOnline(now, BOARD_COMM_GAME_ONLINE_TIMEOUT_MS) &&
        Game_GetBulletSpeed(&bullet_speed, NULL) && isfinite(bullet_speed) &&
        (bullet_speed >= 0.0f) && (bullet_speed <= 100.0f)) {
      status.bullet_speed = bullet_speed;
    } else {
      status.bullet_speed = 0.0f;
    }

    (void)board_comm_send_status(now, &status);

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BOARD_COMM_PERIOD_MS));
  }
}
