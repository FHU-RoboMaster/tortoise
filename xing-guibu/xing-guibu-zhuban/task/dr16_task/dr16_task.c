/**
 * @file dr16_task.c
 * @brief 主板 DR16 遥控器接收任务（UART5）。
 */
#include "dr16_task.h"

#include <stddef.h>

#include "FreeRTOS.h"
#include "board_config.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "dr16.h"
#include "task.h"
#include "usart.h"

#ifndef BOARD_IS_MAIN
#error "This dr16_task.c belongs to the main board (BOARD_IS_MAIN)"
#endif

//! 全局 DR16 对象指针，供其他业务模块读取遥控器状态。
DR16_t *dr16 = NULL;

//! DR16 FreeRTOS 任务：主板初始化 UART5 接收，并周期性刷新在线状态和解析结果。
void dr16_task(void *argument) {
  RM_UNUSED(argument);

  LOG_DEBUG("DR16任务", "任务开始初始化遥控器");
  static DR16_t dr16_instance;
  err_t status = DR16_Init(&dr16_instance, &huart5);
  dr16_instance.thread_alert = xTaskGetCurrentTaskHandle();

  if (status == OK) {
    status = DR16_Start(&dr16_instance);
  }
  if (status != OK) {
    dr16 = NULL;
    LOG_ERROR("DR16任务", "遥控器启动失败，错误码=%d", (int)status);
    VERIFY(status == OK);
    vTaskDelete(NULL);
    return;
  }

  /* 启动完全成功后才对外发布全局句柄，避免其他任务访问半初始化状态。 */
  dr16 = &dr16_instance;
  LOG_INFO("DR16任务", "遥控器已启动，进入数据更新循环");

  for (;;) {
    DR16_Update(dr16, DR16_OFFLINE_TIMEOUT_MS);
  }
}
