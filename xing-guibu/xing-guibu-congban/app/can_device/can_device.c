/**
 * @file can_device.c
 * @brief 从板 FDCAN2/FDCAN3 初始化、电机注册与双板通信启动。
 */
#include "can_device.h"

#include "board_comm.h"
#include "bsp_log.h"
#include "fdcan.h"
#include "main.h"

static STM32FDCAN_t motor_fdcan;
static STM32FDCAN_t comm_fdcan;
static dj_motor_bus_t dj_bus;
static dm_motor_bus_t dm_bus;

static dj_motor_t chassis[4];
static motor_t trigger;
static motor_t gimbal_yaw;

static err_t register_devices(void) {
  err_t status = dj_motor_bus_init(&dj_bus, &motor_fdcan);
  if (status != OK) {
    return status;
  }
  status = dm_motor_bus_init(&dm_bus, &motor_fdcan);
  if (status != OK) {
    return status;
  }

  /* 逻辑顺序 [FL, FR, RL, RR]，沿用标定 ID 与左右轮方向（待实车装机复核）。 */
  static const uint8_t chassis_ids[4] = {1U, 2U, 4U, 3U};
  static const bool chassis_reversed[4] = {true, false, true, false};
  for (uint8_t i = 0U; i < 4U; ++i) {
    status = dj_motor_init(&chassis[i], &dj_bus, DJ_MOTOR_M3508,
                           chassis_ids[i], chassis_reversed[i]);
    if (status != OK) {
      return status;
    }
  }

  /* 拨盘使用 POS_VEL 模式；YAW 使用 MIT 力矩模式。 */
  status = dm_motor_init(&trigger, &dm_bus, 5U, 0x15U, pos_mode, false);
  if (status != OK) {
    return status;
  }
  status = dm_motor_init(&gimbal_yaw, &dm_bus, 6U, 0x16U, mit_mode, false);
  if (status != OK) {
    return status;
  }

  return board_comm_init(&comm_fdcan, BOARD_COMM_ROLE_SLAVE);
}

static void enter_initial_safe_state(void) {
  const err_t dj_err = dj_motor_zero_and_flush(&dj_bus, DJ_MOTOR_GROUP_200);
  if (dj_err != OK) {
    LOG_WARN("CAN设备", "从板底盘初始安全零帧发送失败 err=%d", (int)dj_err);
  }
  const err_t trig_err = dm_motor_disable(&motor_fdcan, &trigger);
  if (trig_err != OK) {
    LOG_WARN("CAN设备", "从板上电失能拨盘失败 err=%d", (int)trig_err);
  }
  const err_t yaw_err = dm_motor_disable(&motor_fdcan, &gimbal_yaw);
  if (yaw_err != OK) {
    LOG_WARN("CAN设备", "从板上电失能 YAW 失败 err=%d", (int)yaw_err);
  }
}

static void check(err_t status) {
  if (status != OK) {
    Error_Handler();
  }
}

void can_device_Init(void) {
  check(STM32FDCAN_Init(&motor_fdcan, &hfdcan2));
  check(STM32FDCAN_Init(&comm_fdcan, &hfdcan3));
  check(STM32FDCAN_ConfigAcceptAllFilter(&motor_fdcan, FDCAN_RX_FIFO0));
  check(STM32FDCAN_ConfigAcceptAllFilter(&comm_fdcan, FDCAN_RX_FIFO0));
  check(register_devices());
  check(STM32FDCAN_Start(&motor_fdcan));
  check(STM32FDCAN_Start(&comm_fdcan));
  enter_initial_safe_state();
}

dj_motor_t *can_device_get_chassis(uint8_t index) {
  return (index < 4U) ? &chassis[index] : NULL;
}

motor_t *can_device_get_trigger(void) {
  return &trigger;
}

motor_t *can_device_get_gimbal_yaw(void) {
  return &gimbal_yaw;
}
