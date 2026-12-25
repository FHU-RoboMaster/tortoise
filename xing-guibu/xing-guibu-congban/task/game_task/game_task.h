#pragma once

#ifdef __cplusplus
extern "C" {
#endif

//! FreeRTOS 从板裁判系统 game 任务入口。
//! 内部初始化 USART10 上的裁判系统接收与解析逻辑。
void game_task(void *argument);

#ifdef __cplusplus
}
#endif
