/**
 * @file dm_motor_ctrl.c
 * @brief 达妙电机注册表、RX 反馈路由与反馈快照实现。
 */
#include "dm_motor_ctrl.h"

#include <math.h>
#include <string.h>

static void dm_motor_rx_callback(STM32FDCAN_t *fdcan,
                                 const BSP_FDCAN_Frame_t *frame, void *context) {
  (void)fdcan;
  dm_motor_bus_t *bus = (dm_motor_bus_t *)context;
  if ((bus == NULL) || (frame == NULL) ||
      (frame->id_type_ != FDCAN_STANDARD_ID) ||
      (frame->frame_type_ != FDCAN_DATA_FRAME) ||
      (frame->fd_format_ != FDCAN_CLASSIC_CAN) ||
      (frame->size_ != BSP_FDCAN_CLASSIC_DATA_SIZE)) {
    return;
  }

  for (uint8_t i = 0; i < bus->count; ++i) {
    motor_t *motor = bus->motors[i];
    if (motor->mst_id != frame->id_) {
      continue;
    }
    dm_motor_fbdata(motor, frame->data_);
    motor->last_feedback_tick = HAL_GetTick();
    motor->feedback_valid = true;
    return;
  }
}

err_t dm_motor_bus_init(dm_motor_bus_t *bus, STM32FDCAN_t *fdcan) {
  if ((bus == NULL) || (fdcan == NULL)) {
    return PTR_NULL;
  }
  if (fdcan->started_) {
    return STATE_ERR;
  }

  memset(bus, 0, sizeof(*bus));
  bus->fdcan = fdcan;
  const err_t status =
      STM32FDCAN_SubscribeRx(fdcan, dm_motor_rx_callback, bus);
  if (status != OK) {
    memset(bus, 0, sizeof(*bus));
    return status;
  }
  bus->initialized = true;
  return OK;
}

err_t dm_motor_init(motor_t *motor, dm_motor_bus_t *bus, uint16_t motor_id,
                    uint16_t mst_id, mode_e mode, bool reversed) {
  if ((motor == NULL) || (bus == NULL)) {
    return PTR_NULL;
  }
  if (!bus->initialized || (bus->fdcan == NULL) || bus->fdcan->started_) {
    return STATE_ERR;
  }
  if ((mode < mit_mode) || (mode > psi_mode)) {
    return ARG_ERR;
  }
  if ((motor_id == 0U) || (motor_id > 0x7FFU) || (mst_id == 0U) ||
      (mst_id > 0x7FFU)) {
    return ARG_ERR;
  }
  if (bus->count >= DM_MOTOR_BUS_CAPACITY) {
    return FULL;
  }
  for (uint8_t i = 0; i < bus->count; ++i) {
    if (bus->motors[i] == motor) {
      return STATE_ERR;
    }
    if ((bus->motors[i]->id == motor_id) ||
        (bus->motors[i]->mst_id == mst_id)) {
      return ARG_ERR;
    }
  }

  memset(motor, 0, sizeof(*motor));
  motor->id = motor_id;
  motor->mst_id = mst_id;
  motor->bus = bus;
  motor->reversed = reversed;
  motor->ctrl.mode = (uint8_t)mode;
  motor->tmp.PMAX = DM4310_MIT_PMAX;
  motor->tmp.VMAX = DM4310_MIT_VMAX;
  motor->tmp.TMAX = DM4310_MIT_TMAX;
  bus->motors[bus->count++] = motor;
  motor->initialized = true;
  return OK;
}

err_t dm_motor_get_feedback(const motor_t *motor,
                            dm_motor_feedback_t *feedback) {
  if ((motor == NULL) || (feedback == NULL)) {
    return PTR_NULL;
  }
  if (!motor->initialized) {
    return STATE_ERR;
  }

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  feedback->para = motor->para;
  feedback->last_feedback_tick = motor->last_feedback_tick;
  feedback->valid = motor->feedback_valid;
  const int32_t raw_wrap_count = motor->position_wrap_count;
  const bool position_initialized = motor->position_initialized;
  __set_PRIMASK(primask);

  const int32_t logical_wrap_count =
      motor->reversed ? -raw_wrap_count : raw_wrap_count;
  const float position_period = 2.0f * motor->tmp.PMAX;
  feedback->position_wrap_count = logical_wrap_count;
  feedback->total_pos =
      (position_initialized && (position_period > 0.0f) &&
       isfinite(position_period))
          ? ((float)logical_wrap_count * position_period + feedback->para.pos)
          : feedback->para.pos;
  return OK;
}

bool dm_motor_get_valid_feedback(const motor_t *motor,
                                 dm_motor_feedback_t *feedback,
                                 uint32_t now_tick, uint32_t timeout_ticks) {
  if ((feedback == NULL) || (dm_motor_get_feedback(motor, feedback) != OK)) {
    return false;
  }
  if (!feedback->valid ||
      time_after_ms(now_tick, feedback->last_feedback_tick, timeout_ticks)) {
    return false;
  }
  return isfinite(feedback->para.pos) && isfinite(feedback->para.vel) &&
         isfinite(feedback->para.tor) && isfinite(feedback->total_pos);
}

err_t dm_motor_set_pos_vel(motor_t *motor, float pos, float vel) {
  if (motor == NULL) {
    return PTR_NULL;
  }
  if (!motor->initialized || (motor->bus == NULL) ||
      (motor->bus->fdcan == NULL) ||
      (motor->ctrl.mode != (uint8_t)pos_mode)) {
    return STATE_ERR;
  }
  if (!isfinite(pos) || !isfinite(vel)) {
    return ARG_ERR;
  }
  motor->ctrl.pos_set = pos;
  motor->ctrl.vel_set = vel;
  motor->ctrl.tor_set = 0.0f;
  motor->ctrl.kp_set = 0.0f;
  motor->ctrl.kd_set = 0.0f;
  return dm_motor_ctrl_send(motor->bus->fdcan, motor);
}

err_t dm_motor_set_vel(motor_t *motor, float vel) {
  if (motor == NULL) {
    return PTR_NULL;
  }
  if (!motor->initialized || (motor->bus == NULL) ||
      (motor->bus->fdcan == NULL) ||
      (motor->ctrl.mode != (uint8_t)spd_mode)) {
    return STATE_ERR;
  }
  if (!isfinite(vel)) {
    return ARG_ERR;
  }
  motor->ctrl.vel_set = vel;
  motor->ctrl.pos_set = 0.0f;
  motor->ctrl.tor_set = 0.0f;
  motor->ctrl.cur_set = 0.0f;
  motor->ctrl.kp_set = 0.0f;
  motor->ctrl.kd_set = 0.0f;
  return dm_motor_ctrl_send(motor->bus->fdcan, motor);
}

err_t dm_motor_set_mit_torque(motor_t *motor, float torque) {
  if (motor == NULL) {
    return PTR_NULL;
  }
  if (!motor->initialized || (motor->bus == NULL) ||
      (motor->bus->fdcan == NULL) ||
      (motor->ctrl.mode != (uint8_t)mit_mode)) {
    return STATE_ERR;
  }
  if (!isfinite(torque)) {
    return ARG_ERR;
  }
  motor->ctrl.pos_set = 0.0f;
  motor->ctrl.vel_set = 0.0f;
  motor->ctrl.tor_set = abs_clampf(torque, motor->tmp.TMAX);
  motor->ctrl.cur_set = 0.0f;
  motor->ctrl.kp_set = 0.0f;
  motor->ctrl.kd_set = 0.0f;
  return dm_motor_ctrl_send(motor->bus->fdcan, motor);
}

bool dm_motor_is_online(const motor_t *motor, uint32_t now_tick,
                        uint32_t timeout_ticks) {
  if ((motor == NULL) || !motor->initialized) {
    return false;
  }
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const bool valid = motor->feedback_valid;
  const uint32_t last_tick = motor->last_feedback_tick;
  __set_PRIMASK(primask);
  return valid && time_within_ms(now_tick, last_tick, timeout_ticks);
}

bool dm_motor_is_enabled(const motor_t *motor) {
  if ((motor == NULL) || !motor->initialized) {
    return false;
  }
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const int state = motor->para.state;
  __set_PRIMASK(primask);
  return (state == DM_MOTOR_STATE_ENABLED);
}

bool dm_motor_ensure_enabled(motor_t *motor, uint32_t now_tick,
                             uint32_t retry_ms) {
  if ((motor == NULL) || !motor->initialized || (motor->bus == NULL) ||
      (motor->bus->fdcan == NULL)) {
    return false;
  }

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const bool valid = motor->feedback_valid;
  const uint32_t last_tick = motor->last_feedback_tick;
  const int state = motor->para.state;
  __set_PRIMASK(primask);

  /* DM4310 为请求-应答协议：仅当反馈新鲜时才信任缓存的 state。
   * 若电机掉电重启或总线闪断，旧 state==1 已失效，必须重发使能帧唤醒回包，避免永久死锁。 */
  const uint32_t fresh_window =
      ((retry_ms > 0U) && (retry_ms < DM_MOTOR_FEEDBACK_FRESH_MS))
          ? retry_ms
          : DM_MOTOR_FEEDBACK_FRESH_MS;
  const bool fb_fresh =
      valid && time_within_ms(now_tick, last_tick, fresh_window);

  if (fb_fresh && (state == DM_MOTOR_STATE_ENABLED)) {
    return true;
  }
  if (motor->recover_attempted &&
      ((int32_t)(now_tick - motor->last_recover_tick) < (int32_t)retry_ms)) {
    return false;
  }
  motor->last_recover_tick = now_tick;
  motor->recover_attempted = true;
  if (fb_fresh && (state >= DM_MOTOR_STATE_FAULT_MIN)) {
    (void)dm_motor_clear_err(motor->bus->fdcan, motor);
  } else {
    (void)dm_motor_enable(motor->bus->fdcan, motor);
  }
  return false;
}

err_t dm_motor_get_tx_stats(const motor_t *motor, uint32_t *ok_count,
                            uint32_t *fail_count) {
  if ((motor == NULL) || (ok_count == NULL) || (fail_count == NULL)) {
    return PTR_NULL;
  }
  *ok_count = motor->tx_ok_count;
  *fail_count = motor->tx_fail_count;
  return OK;
}
