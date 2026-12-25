/**
 * @file can_device.c
 * @brief 主板 FDCAN1/FDCAN3 初始化、电机注册与双板通信启动。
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

static dj_motor_t friction_left;
static dj_motor_t friction_right;
static motor_t pitch_big;
static motor_t pitch_small;

static err_t register_devices(void) {
  err_t status = dj_motor_bus_init(&dj_bus, &motor_fdcan);
  if (status != OK) {
    return status;
  }
  status = dm_motor_bus_init(&dm_bus, &motor_fdcan);
  if (status != OK) {
    return status;
  }

  /* 摩擦轮转向待实车装机后按实际安装方向标定 reversed。
   * 大 pitch 使用 POS_VEL 固定位点；小 pitch 使用 MIT 力矩模式。 */
  status = dj_motor_init(&friction_left, &dj_bus, DJ_MOTOR_M3508, 1U, false);
  if (status != OK) {
    return status;
  }
  status = dj_motor_init(&friction_right, &dj_bus, DJ_MOTOR_M3508, 2U, false);
  if (status != OK) {
    return status;
  }
  status = dm_motor_init(&pitch_big, &dm_bus, 3U, 0x13U, pos_mode, false);
  if (status != OK) {
    return status;
  }
  status = dm_motor_init(&pitch_small, &dm_bus, 4U, 0x14U, mit_mode, false);
  if (status != OK) {
    return status;
  }

  return board_comm_init(&comm_fdcan, BOARD_COMM_ROLE_MAIN);
}

static void enter_initial_safe_state(void) {
  /* 上电初态下发零指令与失能帧；台架无总线上电时仅告警不死机，运行期任务会继续兜底。 */
  const err_t dj_err = dj_motor_zero_and_flush(&dj_bus, DJ_MOTOR_GROUP_200);
  if (dj_err != OK) {
    LOG_WARN("CAN设备", "主板摩擦轮初始安全零帧发送失败 err=%d", (int)dj_err);
  }
  const err_t big_err = dm_motor_disable(&motor_fdcan, &pitch_big);
  if (big_err != OK) {
    LOG_WARN("CAN设备", "主板上电失能大 pitch 失败 err=%d", (int)big_err);
  }
  const err_t small_err = dm_motor_disable(&motor_fdcan, &pitch_small);
  if (small_err != OK) {
    LOG_WARN("CAN设备", "主板上电失能小 pitch 失败 err=%d", (int)small_err);
  }
}

static void check(err_t status) {
  if (status != OK) {
    Error_Handler();
  }
}

void can_device_Init(void) {
  check(STM32FDCAN_Init(&motor_fdcan, &hfdcan1));
  check(STM32FDCAN_Init(&comm_fdcan, &hfdcan3));
  check(STM32FDCAN_ConfigAcceptAllFilter(&motor_fdcan, FDCAN_RX_FIFO0));
  check(STM32FDCAN_ConfigAcceptAllFilter(&comm_fdcan, FDCAN_RX_FIFO0));
  check(register_devices());
  check(STM32FDCAN_Start(&motor_fdcan));
  check(STM32FDCAN_Start(&comm_fdcan));
  enter_initial_safe_state();
}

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
