#include "FreeRTOS.h"
#include "task.h"

#include "board_config.h"
#include "cmsis_os2.h"

#include <stdalign.h>

/* FreeRTOS 动态堆放到 .axi_ram (RAM_D1)，释放 DTCM 空间。 */
alignas(8) uint8_t ucHeap[configTOTAL_HEAP_SIZE]
    __attribute__((section(".axi_ram")));

extern void chassis_task(void *argument);
extern void gimbal_task(void *argument);
extern void shoot_task(void *argument);
extern void board_comm_task(void *argument);
extern void dr16_task(void *argument);
extern void imu_485_task(void *argument);
extern void game_task(void *argument);
extern void vision_task(void *argument);

void MX_FREERTOS_Init(void);

void vApplicationStackOverflowHook(xTaskHandle xTask, char *pcTaskName) {
  (void)xTask;
  (void)pcTaskName;
}

void vApplicationMallocFailedHook(void) {}

void MX_FREERTOS_Init(void) {
#ifdef BOARD_IS_MAIN
  static const osThreadAttr_t dr16_attributes = {
      .name = "dr16",
      .stack_size = 1024 * 4,
      .priority = (osPriority_t)osPriorityNormal,
  };
  const osThreadAttr_t imu_attributes = {
      .name = "imu",
      .stack_size = 1024 * 4,
      .priority = (osPriority_t)osPriorityHigh,
  };
  const osThreadAttr_t vision_attributes = {
      .name = "vision",
      .stack_size = 1024 * 4,
      .priority = (osPriority_t)osPriorityBelowNormal,
  };
  (void)osThreadNew(dr16_task, NULL, &dr16_attributes);
  (void)osThreadNew(imu_485_task, NULL, &imu_attributes);
  (void)osThreadNew(vision_task, NULL, &vision_attributes);
#else
  static const osThreadAttr_t game_attributes = {
      .name = "game",
      .stack_size = 1024 * 4,
      .priority = (osPriority_t)osPriorityNormal,
  };
  (void)osThreadNew(game_task, NULL, &game_attributes);
#endif

  static const osThreadAttr_t gimbal_attributes = {
      .name = "gimbal",
      .stack_size = 1024 * 4,
      .priority = (osPriority_t)osPriorityHigh,
  };
  static const osThreadAttr_t chassis_attributes = {
      .name = "chassis",
      .stack_size = 1024 * 4,
      .priority = (osPriority_t)osPriorityNormal,
  };
  static const osThreadAttr_t shoot_attributes = {
      .name = "shoot",
      .stack_size = 1024 * 4,
      .priority = (osPriority_t)osPriorityNormal,
  };
  static const osThreadAttr_t board_comm_attributes = {
      .name = "board_comm",
      .stack_size = 1024 * 4,
      .priority = (osPriority_t)osPriorityNormal,
  };
  (void)osThreadNew(gimbal_task, NULL, &gimbal_attributes);
  (void)osThreadNew(chassis_task, NULL, &chassis_attributes);
  (void)osThreadNew(shoot_task, NULL, &shoot_attributes);
  (void)osThreadNew(board_comm_task, NULL, &board_comm_attributes);
}
