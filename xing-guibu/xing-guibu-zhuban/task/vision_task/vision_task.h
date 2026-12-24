#pragma once

#include "vision_link.h"

#ifdef __cplusplus
extern "C" {
#endif

//! 全局视觉通信对象指针，供云台与发射模块经 Vision_GetSnapshot() 只读获取目标快照。
extern Vision_t *vision;

//! FreeRTOS 中视觉通信任务入口（USB CDC）。
void vision_task(void *argument);

#ifdef __cplusplus
}
#endif
