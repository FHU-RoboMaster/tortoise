/**
 * @file shoot_task.c
 * @brief 从板拨盘发射控制任务实现。
 */
#include "shoot_task.h"
#include "shoot_control.h"

#include "FreeRTOS.h"
#include "board_config.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "task.h"

#ifndef BOARD_IS_SLAVE
#error "This shoot_task.c belongs to the slave board (BOARD_IS_SLAVE)"
#endif

volatile err_t shoot_status = PENDING;

void shoot_task(void *argument) {
  RM_UNUSED(argument);

  LOG_DEBUG("发射任务", "任务开始初始化从板拨盘控制");
  shoot_control_init();
  LOG_INFO("发射任务", "从板拨盘控制已就绪");
  shoot_status = OK;

  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    Shoot_Mode();
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2U));
  }
}
