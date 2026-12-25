/**
 * @file shoot_task.c
 * @brief 主板发射控制任务实现（摩擦轮速度闭环与发射模式生成）。
 */
#include "shoot_task.h"
#include "shoot_control.h"

#include "FreeRTOS.h"
#include "board_config.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "task.h"

#ifndef BOARD_IS_MAIN
#error "This shoot_task.c belongs to the main board (BOARD_IS_MAIN)"
#endif

volatile err_t shoot_status = PENDING;

void shoot_task(void *argument) {
  RM_UNUSED(argument);

  LOG_DEBUG("发射任务", "任务开始初始化主板发射控制");
  shoot_control_init();
  shoot_speed_pid_init();
  LOG_INFO("发射任务", "主板摩擦轮与发射模式控制已就绪");
  shoot_status = OK;

  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    Shoot_Mode();
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2U));
  }
}
