/**
 * @file chassis_task.c
 * @brief 主板底盘指令生成任务实现。
 */
#include "chassis_task.h"
#include "chassis_control.h"

#include "FreeRTOS.h"
#include "board_config.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "task.h"

#ifndef BOARD_IS_MAIN
#error "This chassis_task.c belongs to the main board (BOARD_IS_MAIN)"
#endif

volatile err_t chassis_status = PENDING;

void chassis_task(void *argument) {
  RM_UNUSED(argument);

  LOG_DEBUG("底盘任务", "任务开始初始化主板底盘指令生成");
  chassis_control_init();
  LOG_INFO("底盘任务", "主板底盘指令生成已就绪");
  chassis_status = OK;

  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    Chassis_Mode();
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2U));
  }
}
