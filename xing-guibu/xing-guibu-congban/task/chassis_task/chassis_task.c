/**
 * @file chassis_task.c
 * @brief 从板底盘四轮速度闭环任务实现。
 */
#include "chassis_task.h"
#include "chassis_control.h"

#include "FreeRTOS.h"
#include "board_config.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "task.h"

#ifndef BOARD_IS_SLAVE
#error "This chassis_task.c belongs to the slave board (BOARD_IS_SLAVE)"
#endif

volatile err_t chassis_status = PENDING;

void chassis_task(void *argument) {
  RM_UNUSED(argument);

  LOG_DEBUG("底盘任务", "任务开始初始化从板底盘控制");
  chassis_control_init();
  chassis_speed_pid_init();
  LOG_INFO("底盘任务", "从板四轮速度环 PID 已初始化");
  chassis_status = OK;

  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    Chassis_Mode();
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2U));
  }
}
