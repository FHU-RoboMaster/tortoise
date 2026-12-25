/**
 * @file imu_485_task.c
 * @brief 主板 RS485 IMU（DM-IMU-L1，USART2）轮询与接收任务。
 */
#include "imu_485_task.h"

#include "FreeRTOS.h"
#include "board_config.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "imu_rs485.h"
#include "task.h"
#include "usart.h"

#ifndef BOARD_IS_MAIN
#error "This imu_485_task.c belongs to the main board (BOARD_IS_MAIN)"
#endif

IMU485_t *imu_485_device = NULL;

void imu_485_task(void *argument) {
  RM_UNUSED(argument);

  LOG_DEBUG("IMU485任务", "任务开始初始化 RS485 IMU (USART2)");
  static IMU485_t instance;
  err_t status = imu_485_init(&instance, &huart2);
  instance.thread_alert = xTaskGetCurrentTaskHandle();

  if (status == OK) {
    status = imu_485_start(&instance);
  }
  if (status != OK) {
    imu_485_device = NULL;
    LOG_ERROR("IMU485任务", "RS485 IMU 启动失败，错误码=%d", (int)status);
    ASSERT(status == OK);
    vTaskDelete(NULL);
    return;
  }

  /* 启动完全成功后才对外发布全局句柄，并配置手动交替轮询。 */
  imu_485_enable_auto_cycle(&instance, false);
  imu_485_device = &instance;
  LOG_INFO("IMU485任务", "RS485 IMU 已启动，GYRO+EULER 交替轮询（各 500Hz）");

  /* 交替请求 GYRO 与 EULER：每 1 ms 节拍一次，两项各占 2 ms 周期。 */
  uint8_t next_rid = (uint8_t)IMU485_RID_GYRO;
  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    if (!imu_485_device->active_rx && (imu_485_device->tx_inflight == 0u)) {
      const imu485_rid_t rid = (imu485_rid_t)next_rid;
      if (imu_485_request(imu_485_device, rid) == OK) {
        next_rid = (rid == IMU485_RID_GYRO) ? (uint8_t)IMU485_RID_EULER
                                            : (uint8_t)IMU485_RID_GYRO;
      }
    }
    imu_485_update(imu_485_device, IMU485_OFFLINE_TIMEOUT_MS);
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1U));
  }
}
