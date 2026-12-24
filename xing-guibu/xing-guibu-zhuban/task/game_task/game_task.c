/**
 * @file game_task.c
 * @brief 从板裁判系统接收任务（UART10）。
 */
#include "game_task.h"

#include "FreeRTOS.h"
#include "comp_utils.h"
#include "game.h"
#include "task.h"
#include "usart.h"

#define GAME_TASK_UPDATE_TIMEOUT_MS (10U)

Game_t *game = NULL;

void game_task(void *argument) {
  RM_UNUSED(argument);

#ifdef BOARD_IS_SLAVE
  static Game_t game_instance;
  remote_control_data_init();
  err_t status = Game_Init(&game_instance, &huart10, &custom_robot_data);
  game = &game_instance;
  game_instance.thread_alert = xTaskGetCurrentTaskHandle();
  if (status == OK) {
    status = Game_Start(game);
  }
  if (status != OK) {
    vTaskDelete(NULL);
    return;
  }
  for (;;) {
    Game_Update(game, GAME_TASK_UPDATE_TIMEOUT_MS);
  }
#else
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000U));
  }
#endif
}
