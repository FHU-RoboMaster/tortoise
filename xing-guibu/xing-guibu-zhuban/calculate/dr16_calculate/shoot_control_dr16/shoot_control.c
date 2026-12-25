/**
 * @file shoot_control.c
 * @brief 主板发射控制实现（摩擦轮速度闭环、就绪/掉速检测与单/连发模式生成）。
 */
#include "shoot_control.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "FreeRTOS.h"
#include "board_comm.h"
#include "bsp_log.h"
#include "can_device.h"
#include "chassis_control.h"
#include "dj_motor_ctrl.h"
#include "dr16.h"
#include "gimbal_control.h"
#include "main.h"
#include "pid_device.h"
#include "pid_location.h"
#include "task.h"
#include "vision_task.h"

extern DR16_t *dr16;

#define SHOOT_MOTOR_TIMEOUT_MS (20U)
#define FRICTION_RPM (2000.0f)
#define FRICTION_READY_RPM (1600.0f)
#define FRICTION_DROP_RPM (1000.0f)
#define FRICTION_READY_CYCLES (10U)
#define FRICTION_PID_KP (10.0f)
#define FRICTION_PID_KI (0.0f)
#define FRICTION_PID_KD (0.0f)
#define FRICTION_PID_MAX_OUTPUT (12000.0f)
#define FRICTION_PID_INTEGRAL_LIMIT (3000.0f)
#define FRICTION_PID_OUTPUT_RC (0.0015f)
#define FRICTION_PID_DERIVATIVE_RC (0.0015f)

static dj_motor_t *friction[2];
static PIDInstance friction_pid[2];
static pid_device_t friction_pid_device[2];
static shoot_control_comm_state_t shoot_comm_out;
static bool local_friction_ready;
static uint8_t friction_ready_count;
static err_t friction_stop_err = OK;

void shoot_control_init(void) {
  friction[0] = can_device_get_friction_left();
  friction[1] = can_device_get_friction_right();
  local_friction_ready = false;
  friction_ready_count = 0U;
  friction_stop_err = OK;
  taskENTER_CRITICAL();
  memset(&shoot_comm_out, 0, sizeof(shoot_comm_out));
  taskEXIT_CRITICAL();
}

void shoot_speed_pid_init(void) {
  for (uint8_t i = 0U; i < 2U; ++i) {
    PIDInit(&friction_pid[i], FRICTION_PID_KP, FRICTION_PID_KI,
            FRICTION_PID_KD, FRICTION_PID_MAX_OUTPUT,
            FRICTION_PID_INTEGRAL_LIMIT, 0.0f,
            PID_Integral_Limit | PID_Derivative_On_Measurement |
                PID_OutputFilter | PID_DerivativeFilter,
            0.0f, 0.0f, FRICTION_PID_OUTPUT_RC, FRICTION_PID_DERIVATIVE_RC);
    const err_t bind = pid_device_init(&friction_pid_device[i], friction[i],
                                       PID_DEVICE_POSITIONAL, &friction_pid[i],
                                       NULL);
    if (bind != OK) {
      LOG_ERROR("发射计算", "摩擦轮 PID 设备绑定失败 index=%u err=%d",
                (unsigned)i, (int)bind);
    }
  }
}

void shoot_control_get_comm_state(shoot_control_comm_state_t *out) {
  if (out == NULL) {
    return;
  }
  taskENTER_CRITICAL();
  *out = shoot_comm_out;
  taskEXIT_CRITICAL();
}

bool shoot_control_friction_ready(void) {
  taskENTER_CRITICAL();
  const bool ready = shoot_comm_out.friction_ready;
  taskEXIT_CRITICAL();
  return ready;
}

uint8_t shoot_control_get_mode(void) {
  taskENTER_CRITICAL();
  const uint8_t mode = shoot_comm_out.mode;
  taskEXIT_CRITICAL();
  return mode;
}

void Shoot_Mode(void) {
  if ((friction[0] == NULL) || (friction[1] == NULL)) {
    local_friction_ready = false;
    taskENTER_CRITICAL();
    shoot_comm_out.friction_ready = false;
    shoot_comm_out.mode = 0U;
    taskEXIT_CRITICAL();
    return;
  }

  const uint32_t now = HAL_GetTick();
  const bool armed = chassis_control_is_armed();
  gimbal_control_comm_state_t gimbal = {0};
  gimbal_control_get_comm_state(&gimbal);
  const bool gimbal_active = gimbal.active;
  const bool fold_seq = gimbal.fold_seq_active;

  board_comm_status_t peer = {0};
  const bool link = board_comm_get_status(now, &peer);
  const bool dial_ok =
      link && ((peer.flags & BOARD_STATUS_DIAL_ONLINE) != 0U);

  const bool friction_on = armed && gimbal_active && !fold_seq;
  bool friction_stop = !friction_on;
  if (friction_on) {
    dj_motor_feedback_t fb[2] = {0};
    bool feedback_ok = true;
    for (uint8_t i = 0U; i < 2U; ++i) {
      const bool online =
          dj_motor_is_online(friction[i], now, SHOOT_MOTOR_TIMEOUT_MS);
      const bool fb_ok =
          (dj_motor_get_feedback(friction[i], &fb[i]) == OK) && fb[i].valid;
      if (!online || !fb_ok) {
        feedback_ok = false;
      }
    }

    bool control_ok = feedback_ok;
    if (feedback_ok) {
      for (uint8_t i = 0U; i < 2U; ++i) {
        if (pid_device_control_speed(&friction_pid_device[i], FRICTION_RPM,
                                     0.0f) != OK) {
          control_ok = false;
        }
      }
    }

    if (control_ok) {
      const float left = fabsf((float)fb[0].speed_rpm);
      const float right = fabsf((float)fb[1].speed_rpm);
      if (local_friction_ready) {
        if ((left < FRICTION_DROP_RPM) || (right < FRICTION_DROP_RPM)) {
          local_friction_ready = false;
          friction_ready_count = 0U;
          LOG_WARN("发射计算", "摩擦轮掉速或堵转，暂停供弹");
        }
      } else if ((left >= FRICTION_READY_RPM) &&
                 (right >= FRICTION_READY_RPM)) {
        if (friction_ready_count < FRICTION_READY_CYCLES) {
          ++friction_ready_count;
        }
        if (friction_ready_count >= FRICTION_READY_CYCLES) {
          local_friction_ready = true;
          LOG_INFO("发射计算", "摩擦轮已就绪");
        }
      } else {
        friction_ready_count = 0U;
      }
    } else {
      friction_stop = true;
      if (local_friction_ready) {
        LOG_WARN("发射计算", "摩擦轮反馈或控制异常，暂停供弹");
      }
    }
  }

  if (friction_stop) {
    local_friction_ready = false;
    friction_ready_count = 0U;
    for (uint8_t i = 0U; i < 2U; ++i) {
      PIDReset(&friction_pid[i]);
    }
    const err_t result =
        dj_motor_zero_and_flush(friction[0]->bus, DJ_MOTOR_GROUP_200);
    if (result != friction_stop_err) {
      if ((result != OK) && (result != BUSY) && (result != FAILED)) {
        LOG_ERROR("发射计算", "摩擦轮停机帧发送失败 err=%d", (int)result);
      }
      friction_stop_err = result;
    }
  }

  uint8_t shoot_mode = 0U;
  cmd_rc_t rc = {0};
  if (armed && gimbal_active && !fold_seq && local_friction_ready && dial_ok &&
      DR16_GetSnapshot(dr16, &rc)) {
    if (rc.ch_res > 0.5f) {
      shoot_mode = 1U;
    } else if (rc.ch_res < -0.5f) {
      shoot_mode = 2U;
    } else if (rc.sw_r == CMD_SW_UP) {
      vision_snapshot_t snap;
      if ((vision != NULL) && Vision_GetSnapshot(vision, &snap) &&
          (snap.data.mode == (uint8_t)VISION_RX_MODE_CTRL_FIRE)) {
        shoot_mode = 2U;
      }
    }
  }

  taskENTER_CRITICAL();
  shoot_comm_out.friction_ready = local_friction_ready;
  shoot_comm_out.mode = shoot_mode;
  taskEXIT_CRITICAL();
}
