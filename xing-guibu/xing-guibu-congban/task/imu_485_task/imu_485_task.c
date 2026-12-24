#include "imu_485_task.h"
#include "bsp_log.h"

#include "FreeRTOS.h"
#include "board_config.h"
#include "comp_utils.h"
#include "imu_rs485.h"
#include "task.h"
#include "usart.h"

IMU485_t *imu_485_device = NULL;// 全局句柄，调试入口

void imu_485_task(void *argument) {
  RM_UNUSED(argument);

#ifdef BOARD_IS_MAIN
  LOG_DEBUG("IMU485任务", "任务开始初始化 RS485 IMU (USART2)");
  static IMU485_t instance;
  err_t status = imu_485_init(&instance, &huart2);
  imu_485_device = &instance;
  instance.thread_alert = xTaskGetCurrentTaskHandle();

  if (status == OK) {
    status = imu_485_start(imu_485_device);
  }
  ASSERT(status == OK);
  if (status != OK) {
    LOG_ERROR("IMU485任务", "RS485 IMU 启动失败，错误码=%d", (int)status);
    vTaskDelete(NULL);
    return;
  }

  LOG_INFO("IMU485任务", "RS485 IMU 已启动，GYRO+EULER 交替轮询（各约 500Hz）");

  /* 交替请求 GYRO 与 EULER：每次请求后间隔 1 ms，两项各占 2 ms 周期。 */
  imu_485_enable_auto_cycle(imu_485_device, false);
  uint8_t next_rid = (uint8_t)IMU485_RID_GYRO;
  for (;;) {
    if (!imu_485_device->active_rx &&
        (imu_485_device->tx_inflight == 0u)) {
      const imu485_rid_t rid = (imu485_rid_t)next_rid;
      if (imu_485_request(imu_485_device, rid) == OK) {
        next_rid = (rid == IMU485_RID_GYRO) ? (uint8_t)IMU485_RID_EULER
                                           : (uint8_t)IMU485_RID_GYRO;
      }
    }
    imu_485_update(imu_485_device, IMU485_OFFLINE_TIMEOUT_MS);
    vTaskDelay(pdMS_TO_TICKS(1U));
  }
#else
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000U));
  }
#endif
}
