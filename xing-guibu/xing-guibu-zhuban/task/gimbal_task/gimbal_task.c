/**
 * @file gimbal_task.c
 * @brief 云台控制任务实现。
 */
#include "gimbal_task.h"
#include "gimbal_control.h"

#include "FreeRTOS.h"
#include "board_comm.h"
#include "board_config.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "task.h"

volatile err_t gimbal_status = PENDING;

void gimbal_task(void *argument) {
  RM_UNUSED(argument);

  LOG_DEBUG("云台任务", "任务开始初始化云台控制");
  gimbal_control_init();

#ifdef BOARD_IS_MAIN
  LOG_INFO("云台任务", "主板 pitch/视觉控制已就绪");
#else
  LOG_INFO("云台任务", "从板 YAW 控制已就绪");
#endif
  gimbal_status = OK;

#ifdef BOARD_IS_SLAVE
  /* 从板：CAN3 收到主板命令后立即唤醒本任务施加 YAW 力矩；
   * 最长 2 ms 超时执行一次本地保持/状态刷新。 */
  board_comm_set_notify_task(xTaskGetCurrentTaskHandle());
  for (;;) {
    uint32_t notify_value = 0U;
    (void)xTaskNotifyWait(0U, BOARD_COMM_RX_NOTIFY, &notify_value,
                          pdMS_TO_TICKS(2U));
    Gimbal_Mode();
  }
#else
  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    Gimbal_Mode();
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2U));
  }
#endif
}
