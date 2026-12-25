/**
 * @file freertos.c
 * @brief 从板 FreeRTOS 堆分配、异常保护钩子与任务创建。
 */
#include "FreeRTOS.h"
#include "task.h"

#include "board_config.h"
#include "bsp_log.h"
#include "cmsis_os2.h"
#include "main.h"

#include <stdalign.h>
#include <stdint.h>

#ifndef BOARD_IS_SLAVE
#error "This freertos.c belongs to the slave board (BOARD_IS_SLAVE)"
#endif

/* FreeRTOS 动态堆放到 .axi_ram (RAM_D1)，释放 DTCM 空间。 */
alignas(8) uint8_t ucHeap[configTOTAL_HEAP_SIZE]
    __attribute__((section(".axi_ram")));

/* 供调试器在 Debug/Release 下直接观测 RTOS 致命异常来源。 */
__attribute__((used)) volatile uint32_t g_rtos_fault_code = 0U;
__attribute__((used)) volatile const char *g_rtos_fault_task = NULL;

extern void game_task(void *argument);
extern void gimbal_task(void *argument);
extern void chassis_task(void *argument);
extern void shoot_task(void *argument);
extern void board_comm_task(void *argument);

void MX_FREERTOS_Init(void);

static void rtos_create_thread_or_halt(osThreadFunc_t func,
                                       const osThreadAttr_t *attr) {
  if (osThreadNew(func, NULL, attr) == NULL) {
    g_rtos_fault_code = 3U;
    g_rtos_fault_task = (attr != NULL) ? attr->name : NULL;
    Error_Handler();
  }
}

void vApplicationStackOverflowHook(xTaskHandle xTask, char *pcTaskName) {
  (void)xTask;
  __disable_irq();
  g_rtos_fault_code = 1U;
  g_rtos_fault_task = pcTaskName;
#if BSP_LOG_ENABLED
  SEGGER_RTT_WriteString(BSP_LOG_CHANNEL_TERMINAL,
                         "\r\n[FATAL][RTOS] Stack overflow: ");
  SEGGER_RTT_WriteString(BSP_LOG_CHANNEL_TERMINAL,
                         (pcTaskName != NULL) ? pcTaskName : "unknown");
  SEGGER_RTT_WriteString(BSP_LOG_CHANNEL_TERMINAL, "\r\n");
#endif
  for (;;) {
  }
}

void vApplicationMallocFailedHook(void) {
  __disable_irq();
  g_rtos_fault_code = 2U;
  g_rtos_fault_task = NULL;
#if BSP_LOG_ENABLED
  SEGGER_RTT_WriteString(BSP_LOG_CHANNEL_TERMINAL,
                         "\r\n[FATAL][RTOS] FreeRTOS malloc failed\r\n");
#endif
  for (;;) {
  }
}

void MX_FREERTOS_Init(void) {
  static const osThreadAttr_t game_attributes = {
      .name = "game",
      .stack_size = 1024U * 4U,
      .priority = (osPriority_t)osPriorityNormal,
  };
  static const osThreadAttr_t gimbal_attributes = {
      .name = "gimbal",
      .stack_size = 1024U * 4U,
      .priority = (osPriority_t)osPriorityHigh,
  };
  static const osThreadAttr_t chassis_attributes = {
      .name = "chassis",
      .stack_size = 1024U * 4U,
      .priority = (osPriority_t)osPriorityNormal,
  };
  static const osThreadAttr_t shoot_attributes = {
      .name = "shoot",
      .stack_size = 1024U * 4U,
      .priority = (osPriority_t)osPriorityNormal,
  };
  static const osThreadAttr_t board_comm_attributes = {
      .name = "board_comm",
      .stack_size = 1024U * 4U,
      .priority = (osPriority_t)osPriorityNormal,
  };

  rtos_create_thread_or_halt(game_task, &game_attributes);
  rtos_create_thread_or_halt(gimbal_task, &gimbal_attributes);
  rtos_create_thread_or_halt(chassis_task, &chassis_attributes);
  rtos_create_thread_or_halt(shoot_task, &shoot_attributes);
  rtos_create_thread_or_halt(board_comm_task, &board_comm_attributes);
}
