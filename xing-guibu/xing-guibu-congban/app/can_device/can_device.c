/**
 * @file can_device.c
 * @brief 按板角色初始化 FDCAN、注册电机并启动 CAN3 双板通信。
 */
#include "can_device.h"

#include "board_comm.h"
#include "fdcan.h"
#include "main.h"

#ifdef BOARD_IS_MAIN
#define MOTOR_FDCAN_HANDLE (&hfdcan1)
#define COMM_ROLE BOARD_COMM_ROLE_MAIN
#else
#define MOTOR_FDCAN_HANDLE (&hfdcan2)
#define COMM_ROLE BOARD_COMM_ROLE_SLAVE
#endif

static STM32FDCAN_t motor_fdcan;
static STM32FDCAN_t comm_fdcan;
static dj_motor_bus_t dj_bus;
static dm_motor_bus_t dm_bus;

#ifdef BOARD_IS_MAIN
static dj_motor_t friction_left;
static dj_motor_t friction_right;
static motor_t pitch_big;
static motor_t pitch_small;
#else
static dj_motor_t chassis[4];
static motor_t trigger;
static motor_t gimbal_yaw;
#endif

static err_t register_devices(void) {
  err_t status = dj_motor_bus_init(&dj_bus, &motor_fdcan);
  if (status != OK) {
    return status;
  }
  status = dm_motor_bus_init(&dm_bus, &motor_fdcan);
  if (status != OK) {
    return status;
  }

  /* 大 pitch/拨盘使用位置-速度模式；小 pitch 与 YAW 使用 MIT 力矩模式，由主板 IMU 双环输出力矩。 */
#ifdef BOARD_IS_MAIN
  status = dj_motor_init(&friction_left, &dj_bus, DJ_MOTOR_M3508, 1, false);
  if (status != OK) {
    return status;
  }
  status = dj_motor_init(&friction_right, &dj_bus, DJ_MOTOR_M3508, 2, false);
  if (status != OK) {
    return status;
  }
  status = dm_motor_init(&pitch_big, &dm_bus, 3, 0x13, pos_mode, false);
  if (status != OK) {
    return status;
  }
  status = dm_motor_init(&pitch_small, &dm_bus, 4, 0x14, mit_mode, false);
  if (status != OK) {
    return status;
  }
#else
  /* 逻辑顺序 [FL, FR, RL, RR]，沿用旧车标定的 ID 与方向。 */
  static const uint8_t chassis_ids[4] = {1U, 2U, 4U, 3U};
  static const bool chassis_reversed[4] = {true, false, true, false};
  for (uint8_t i = 0; i < 4U; ++i) {
    status = dj_motor_init(&chassis[i], &dj_bus, DJ_MOTOR_M3508,
                           chassis_ids[i], chassis_reversed[i]);
    if (status != OK) {
      return status;
    }
  }
  status = dm_motor_init(&trigger, &dm_bus, 5, 0x15, pos_mode, false);
  if (status != OK) {
    return status;
  }
  status = dm_motor_init(&gimbal_yaw, &dm_bus, 6, 0x16, mit_mode, false);
  if (status != OK) {
    return status;
  }
#endif

  return board_comm_init(&comm_fdcan, COMM_ROLE);
}

static err_t safe_state(void) {
  const err_t status = dj_motor_zero_and_flush(&dj_bus, DJ_MOTOR_GROUP_200);
  if (status != OK) {
    return status;
  }
#ifdef BOARD_IS_MAIN
  dm_motor_disable(&motor_fdcan, &pitch_big);
  dm_motor_disable(&motor_fdcan, &pitch_small);
#else
  dm_motor_disable(&motor_fdcan, &trigger);
  dm_motor_disable(&motor_fdcan, &gimbal_yaw);
#endif
  return OK;
}

static void check(err_t status) {
  if (status != OK) {
    Error_Handler();
  }
}

void can_device_Init(void) {
  check(STM32FDCAN_Init(&motor_fdcan, MOTOR_FDCAN_HANDLE));
  check(STM32FDCAN_Init(&comm_fdcan, &hfdcan3));
  check(STM32FDCAN_ConfigAcceptAllFilter(&motor_fdcan, FDCAN_RX_FIFO0));
  check(STM32FDCAN_ConfigAcceptAllFilter(&comm_fdcan, FDCAN_RX_FIFO0));
  check(register_devices());
  check(STM32FDCAN_Start(&motor_fdcan));
  check(STM32FDCAN_Start(&comm_fdcan));
  check(safe_state());
}

#ifdef BOARD_IS_MAIN
dj_motor_t *can_device_get_friction_left(void) {
  return &friction_left;
}

dj_motor_t *can_device_get_friction_right(void) {
  return &friction_right;
}

motor_t *can_device_get_pitch_big(void) {
  return &pitch_big;
}

motor_t *can_device_get_pitch_small(void) {
  return &pitch_small;
}
#else
dj_motor_t *can_device_get_chassis(uint8_t index) {
  return (index < 4U) ? &chassis[index] : NULL;
}

motor_t *can_device_get_trigger(void) {
  return &trigger;
}

motor_t *can_device_get_gimbal_yaw(void) {
  return &gimbal_yaw;
}
#endif
