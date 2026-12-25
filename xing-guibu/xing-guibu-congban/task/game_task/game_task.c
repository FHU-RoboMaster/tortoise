/**
 * @file game_task.c
 * @brief 从板裁判系统接收任务（USART10）。
 */
#include "game_task.h"

#include "FreeRTOS.h"
#include "board_config.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "game.h"
#include "task.h"
#include "usart.h"

#ifndef BOARD_IS_SLAVE
#error "This game_task.c belongs to the slave board (BOARD_IS_SLAVE)"
#endif

#define GAME_TASK_UPDATE_TIMEOUT_MS (10U)

Game_t *game = NULL;

void game_task(void *argument) {
  RM_UNUSED(argument);

  static Game_t game_instance;
  remote_control_data_init();
  err_t status = Game_Init(&game_instance, &huart10, &custom_robot_data);
  game_instance.thread_alert = xTaskGetCurrentTaskHandle();

  if (status == OK) {
    status = Game_Start(&game_instance);
  }
  if (status != OK) {
    game = NULL;
    LOG_ERROR("裁判任务", "裁判系统 USART10 启动失败，错误码=%d", (int)status);
    vTaskDelete(NULL);
    return;
  }

  /* 启动完全成功后才对外发布全局句柄。 */
  game = &game_instance;
  LOG_INFO("裁判任务", "裁判系统 USART10 接收已就绪");

  for (;;) {
    Game_Update(game, GAME_TASK_UPDATE_TIMEOUT_MS);
  }
}
