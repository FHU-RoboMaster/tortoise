/**
 * @file board_comm.c
 * @brief CAN3 CAN FD 双板心跳、命令与状态收发。
 */
#include "board_comm.h"

#include "comp_utils.h"
#include "main.h"
#include <math.h>
#include <string.h>

#define BOARD_COMM_MAGIC (0xA5U)
#define BOARD_COMM_VERSION (3U)
#define BOARD_COMM_FLAG_HEARTBEAT (0x01U)

_Static_assert(sizeof(board_comm_frame_t) == BOARD_COMM_FRAME_SIZE,
               "board_comm_frame_t size mismatch");
_Static_assert(sizeof(board_comm_command_t) <= BOARD_COMM_PAYLOAD_SIZE,
               "board_comm_command_t too large");
_Static_assert(sizeof(board_comm_status_t) <= BOARD_COMM_PAYLOAD_SIZE,
               "board_comm_status_t too large");

static STM32FDCAN_t *comm_fdcan;
static board_comm_role_e local_role;
static uint16_t tx_seq;
static volatile board_comm_frame_t peer_frame;
static volatile uint32_t peer_last_tick;
static volatile TaskHandle_t notify_task;

static uint32_t peer_can_id(void) {
  return (local_role == BOARD_COMM_ROLE_MAIN) ? BOARD_COMM_ID_SLAVE_TO_MAIN
                                              : BOARD_COMM_ID_MAIN_TO_SLAVE;
}

static void board_comm_rx_callback(STM32FDCAN_t *fdcan,
                                   const BSP_FDCAN_Frame_t *frame,
                                   void *context) {
  (void)fdcan;
  (void)context;
  if ((frame == NULL) || (frame->id_ != peer_can_id()) ||
      (frame->id_type_ != FDCAN_STANDARD_ID) ||
      (frame->frame_type_ != FDCAN_DATA_FRAME) ||
      (frame->fd_format_ != FDCAN_FD_CAN) ||
      (frame->size_ != BOARD_COMM_FRAME_SIZE)) {
    return;
  }

  board_comm_frame_t rx;
  memcpy(&rx, frame->data_, sizeof(rx));
  if ((rx.magic != BOARD_COMM_MAGIC) || (rx.version != BOARD_COMM_VERSION) ||
      (rx.src_role == (uint8_t)local_role) ||
      (rx.payload_len > BOARD_COMM_PAYLOAD_SIZE)) {
    return;
  }

  peer_frame = rx;
  peer_last_tick = HAL_GetTick();

  /* 从板收到主板命令后立即唤醒云台任务，避免等下一个 2 ms 周期才施加力矩。 */
  if (notify_task != NULL) {
    BaseType_t woken = pdFALSE;
    xTaskNotifyFromISR(notify_task, BOARD_COMM_RX_NOTIFY, eSetBits, &woken);
    portYIELD_FROM_ISR(woken);
  }
}

err_t board_comm_init(STM32FDCAN_t *fdcan, board_comm_role_e role) {
  if (fdcan == NULL) {
    return PTR_NULL;
  }
  if ((role != BOARD_COMM_ROLE_MAIN) && (role != BOARD_COMM_ROLE_SLAVE)) {
    return ARG_ERR;
  }
  if ((comm_fdcan != NULL) || fdcan->started_) {
    return STATE_ERR;
  }

  comm_fdcan = fdcan;
  local_role = role;
  const err_t status =
      STM32FDCAN_SubscribeRx(fdcan, board_comm_rx_callback, NULL);
  if (status != OK) {
    comm_fdcan = NULL;
    return status;
  }
  peer_frame.magic = 0U;
  peer_last_tick = 0U;
  tx_seq = 0U;
  return OK;
}

static err_t board_comm_send_frame(uint32_t now_ms, const uint8_t *payload,
                                   uint16_t payload_len) {
  if (comm_fdcan == NULL) {
    return STATE_ERR;
  }
  if (payload == NULL) {
    return PTR_NULL;
  }
  if (payload_len > BOARD_COMM_PAYLOAD_SIZE) {
    return SIZE_ERR;
  }

  board_comm_frame_t tx;
  memset(&tx, 0, sizeof(tx));
  tx.magic = BOARD_COMM_MAGIC;
  tx.version = BOARD_COMM_VERSION;
  tx.src_role = (uint8_t)local_role;
  tx.flags = BOARD_COMM_FLAG_HEARTBEAT;
  tx.seq = (uint16_t)(tx_seq + 1U);
  tx.payload_len = payload_len;
  tx.uptime_ms = now_ms;
  memcpy(tx.payload, payload, payload_len);

  const uint32_t can_id = (local_role == BOARD_COMM_ROLE_MAIN)
                              ? BOARD_COMM_ID_MAIN_TO_SLAVE
                              : BOARD_COMM_ID_SLAVE_TO_MAIN;
  const err_t status =
      STM32FDCAN_SendFD(comm_fdcan, can_id, FDCAN_STANDARD_ID, true,
                        (const uint8_t *)&tx, sizeof(tx));
  if (status == OK) {
    tx_seq = tx.seq;
  }
  return status;
}

err_t board_comm_send_command(uint32_t now_ms,
                              const board_comm_command_t *command) {
  if (local_role != BOARD_COMM_ROLE_MAIN) {
    return STATE_ERR;
  }
  if (command == NULL) {
    return PTR_NULL;
  }
  return board_comm_send_frame(now_ms, (const uint8_t *)command,
                               (uint16_t)sizeof(*command));
}

err_t board_comm_send_status(uint32_t now_ms,
                             const board_comm_status_t *status) {
  if (local_role != BOARD_COMM_ROLE_SLAVE) {
    return STATE_ERR;
  }
  if (status == NULL) {
    return PTR_NULL;
  }
  return board_comm_send_frame(now_ms, (const uint8_t *)status,
                               (uint16_t)sizeof(*status));
}

static bool board_comm_get_peer_recent(uint32_t now_ms, uint32_t max_age_ms,
                                       board_comm_frame_t *out) {
  if (out == NULL) {
    return false;
  }

  board_comm_frame_t frame;
  uint32_t last_tick = 0U;
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  frame = peer_frame;
  last_tick = peer_last_tick;
  __set_PRIMASK(primask);

  if ((frame.magic != BOARD_COMM_MAGIC) ||
      time_after_ms(now_ms, last_tick, max_age_ms)) {
    return false;
  }
  *out = frame;
  return true;
}

static bool board_comm_get_payload_recent(uint32_t now_ms, uint32_t max_age_ms,
                                          void *out, uint16_t expected_len) {
  if (out == NULL) {
    return false;
  }
  board_comm_frame_t frame;
  if (!board_comm_get_peer_recent(now_ms, max_age_ms, &frame) ||
      (frame.payload_len != expected_len)) {
    return false;
  }
  memcpy(out, frame.payload, expected_len);
  return true;
}

static bool board_comm_get_payload(uint32_t now_ms, void *out,
                                   uint16_t expected_len) {
  return board_comm_get_payload_recent(now_ms, BOARD_COMM_TIMEOUT_MS, out,
                                       expected_len);
}

static bool board_comm_command_finite(const board_comm_command_t *command) {
  return (command != NULL) && isfinite(command->vx) &&
         isfinite(command->vy) && isfinite(command->wz) &&
         isfinite(command->yaw_rate) && isfinite(command->yaw_torque);
}

bool board_comm_get_command_recent(uint32_t now_ms, uint32_t max_age_ms,
                                   board_comm_command_t *out) {
  if ((local_role != BOARD_COMM_ROLE_SLAVE) || (out == NULL)) {
    return false;
  }
  board_comm_command_t command;
  if (!board_comm_get_payload_recent(now_ms, max_age_ms, &command,
                                     (uint16_t)sizeof(command))) {
    return false;
  }
  if (!board_comm_command_finite(&command)) {
    return false;
  }
  *out = command;
  return true;
}

bool board_comm_get_command(uint32_t now_ms, board_comm_command_t *out) {
  return board_comm_get_command_recent(now_ms, BOARD_COMM_TIMEOUT_MS, out);
}

void board_comm_set_notify_task(TaskHandle_t task) {
  notify_task = task;
}

bool board_comm_get_status(uint32_t now_ms, board_comm_status_t *out) {
  if ((local_role != BOARD_COMM_ROLE_MAIN) || (out == NULL)) {
    return false;
  }
  board_comm_status_t status;
  if (!board_comm_get_payload(now_ms, &status, (uint16_t)sizeof(status))) {
    return false;
  }
  if (!isfinite(status.yaw_angle) || !isfinite(status.bullet_speed)) {
    return false;
  }
  *out = status;
  return true;
}

bool board_comm_peer_online(uint32_t now_ms) {
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const uint8_t magic = peer_frame.magic;
  const uint32_t last_tick = peer_last_tick;
  __set_PRIMASK(primask);

  return (magic == BOARD_COMM_MAGIC) &&
         time_within_ms(now_ms, last_tick, BOARD_COMM_TIMEOUT_MS);
}
