/**
 * @file gimbal_task.c
 * @brief 主板云台控制任务实现（2 ms 周期）。
 */
#include "gimbal_task.h"
#include "gimbal_control.h"

#include "FreeRTOS.h"
#include "board_config.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "task.h"

#ifndef BOARD_IS_MAIN
#error "This gimbal_task.c belongs to the main board (BOARD_IS_MAIN)"
#endif

volatile err_t gimbal_status = PENDING;

void gimbal_task(void *argument) {
  RM_UNUSED(argument);

  LOG_DEBUG("云台任务", "任务开始初始化主板云台控制");
  gimbal_control_init();
  LOG_INFO("云台任务", "主板 pitch/YAW力矩/视觉控制已就绪");
  gimbal_status = OK;

  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    Gimbal_Mode();
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2U));
  }
}
