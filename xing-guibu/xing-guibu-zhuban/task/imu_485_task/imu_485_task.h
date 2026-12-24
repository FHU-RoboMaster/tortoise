#pragma once

#include "imu_rs485.h"

#ifdef __cplusplus
extern "C" {
#endif

extern IMU485_t* imu_485_device; // 全局句柄，调试入口

void imu_485_task(void* argument);

#ifdef __cplusplus
}
#endif
