/**
 * @file shoot_control.c
 * @brief 发射机构控制实现（DR16 遥控器，双板角色区分）。
 *
 * 主板：两路 M3508 摩擦轮速度闭环、摩擦轮就绪判定和发射模式生成。
 * 从板：DM4310 拨盘单发位置外环、连发速度控制和到位/超时保护。
 */
#include "shoot_control.h"

#include <math.h>
#include <stdbool.h>

#include "FreeRTOS.h"
#include "task.h"

#ifdef BOARD_IS_MAIN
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
static volatile bool shoot_friction_ready;
static volatile uint8_t shoot_mode_out;
static uint8_t friction_ready_count;
static err_t friction_stop_err = OK;

void shoot_control_init(void) {
  friction[0] = can_device_get_friction_left();
  friction[1] = can_device_get_friction_right();
  shoot_friction_ready = false;
  shoot_mode_out = 0U;
  friction_ready_count = 0U;
  friction_stop_err = OK;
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

bool shoot_control_friction_ready(void) {
  return shoot_friction_ready;
}

uint8_t shoot_control_get_mode(void) {
  return shoot_mode_out;
}

void Shoot_Mode(void) {
  if ((friction[0] == NULL) || (friction[1] == NULL)) {
    shoot_friction_ready = false;
    shoot_mode_out = 0U;
    return;
  }

  const uint32_t now = HAL_GetTick();
  const bool armed = chassis_control_is_armed();
  const bool gimbal_active = gimbal_control_is_active();
  /* 折叠/收车时序一开始就停火：摩擦轮停转、拨盘停发。 */
  const bool fold_seq = gimbal_control_fold_seq_active();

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
      if (shoot_friction_ready) {
        if ((left < FRICTION_DROP_RPM) || (right < FRICTION_DROP_RPM)) {
          shoot_friction_ready = false;
          friction_ready_count = 0U;
          LOG_WARN("发射计算", "摩擦轮掉速或堵转，暂停供弹");
        }
      } else if ((left >= FRICTION_READY_RPM) &&
                 (right >= FRICTION_READY_RPM)) {
        if (friction_ready_count < FRICTION_READY_CYCLES) {
          ++friction_ready_count;
        }
        if (friction_ready_count >= FRICTION_READY_CYCLES) {
          shoot_friction_ready = true;
          LOG_INFO("发射计算", "摩擦轮已就绪");
        }
      } else {
        friction_ready_count = 0U;
      }
    } else {
      friction_stop = true;
      if (shoot_friction_ready) {
        LOG_WARN("发射计算", "摩擦轮反馈或控制异常，暂停供弹");
      }
    }
  }

  if (friction_stop) {
    shoot_friction_ready = false;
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
  if (armed && gimbal_active && !fold_seq && shoot_friction_ready && dial_ok &&
      DR16_CommandValid(dr16)) {
    const float ch_res = dr16->dr16_cmd.ch_res;
    if (ch_res > 0.5f) {
      shoot_mode = 1U;
    } else if (ch_res < -0.5f) {
      shoot_mode = 2U;
    } else if (dr16->dr16_cmd.sw_r == CMD_SW_UP) {
      /* 右开关视觉档：视觉明确要求开火时按连发模式供弹。 */
      vision_snapshot_t snap;
      if ((vision != NULL) && Vision_GetSnapshot(vision, &snap) &&
          (snap.data.mode == (uint8_t)VISION_RX_MODE_CTRL_FIRE)) {
        shoot_mode = 2U;
      }
    }
  }
  shoot_mode_out = shoot_mode;
}

#else /* BOARD_IS_SLAVE */

#include "board_comm.h"
#include "bsp_log.h"
#include "can_device.h"
#include "dm_motor_ctrl.h"
#include "dm_motor_drv.h"
#include "main.h"

#define SHOOT_DT_S (0.002f)
#define SHOOT_MOTOR_TIMEOUT_MS (20U)
#define DIAL_HOLES (12U) /* 拨盘一圈弹孔数 */
#define DIAL_STEP_RAD \
  (6.283185307179586f / (float)DIAL_HOLES) /* 30 deg/发，按实车拨盘节距标定 */
#define DIAL_SPEED_RAD_S (20.0f)
#define DIAL_HOLD_SPEED_RAD_S (2.0f)
#define DIAL_CONFIRM_CYCLES (5U) /* 单发首拍确认 10 ms */
#define DIAL_SETTLE_CYCLES (5U)
#define DIAL_DONE_RAD (0.0174532925f) /* 1.0 deg 输出轴，避免稳态误差误触发反拨 */
#define DIAL_STOP_RAD_S (0.4f)
#define DIAL_TIMEOUT_MS (1000U) /* 单发兜底超时 */

/* 连发 = 连续单发：每发间隔 20 ms（10 拍 @2 ms） */
#define DIAL_CONTINUOUS_DWELL_CYCLES (10U)

/* 卡弹反拨：反拨 30°（与一个拨齿同角），慢速回抽后保持 */
#define DIAL_REVERSE_RAD (0.523598776f) /* 30 deg，反拨固定 30° */
#define DIAL_REVERSE_SPEED_RAD_S (5.0f)
#define DIAL_REVERSE_MOVE_TIMEOUT_CYCLES (150U) /* 300 ms 未退到位也进入保持 */
#define DIAL_REVERSE_HOLD_CYCLES (25U)          /* 反拨后保持 50 ms */
#define DIAL_REVERSE_MAX_TRIES (3U)

/* 卡弹检测：起转宽限后，位置误差大且实际不转 */
#define DIAL_JAM_ERR_RAD (0.35f)
#define DIAL_JAM_VEL_RAD_S (1.0f)
#define DIAL_JAM_GRACE_CYCLES (25U)   /* 50 ms */
#define DIAL_JAM_CONFIRM_CYCLES (50U) /* 100 ms */

static motor_t *dial_motor;
static bool dm_enabled;
static bool dial_online_prev;
static volatile bool dial_online_out;
static bool dial_pos_valid;
static float dial_pos;
static float dial_prev;

/* 逐发状态机：单发与连发共用同一套“打一发”流程 */
static bool shot_target_valid;
static bool shot_done;
static uint8_t shot_confirm;
static uint8_t shot_settle;
static uint16_t shot_cycles;
static uint16_t shot_stall_cycles;
static float shot_target;
static uint16_t dwell_cycles;

/* 卡弹反拨状态 */
static uint8_t reverse_phase; /* 0 无，1 回抽中，2 保持 */
static uint16_t reverse_cycles;
static uint8_t reverse_tries;
static float reverse_target;
static bool dial_fault;

static uint8_t last_shoot_mode = 0xFFU;

void shoot_control_init(void) {
  dial_motor = can_device_get_trigger();
  dm_enabled = false;
  dial_online_prev = false;
  dial_online_out = false;
  dial_pos_valid = false;
  dial_pos = 0.0f;
  dial_prev = 0.0f;
  shot_target_valid = false;
  shot_done = false;
  shot_confirm = 0U;
  shot_settle = 0U;
  shot_cycles = 0U;
  shot_stall_cycles = 0U;
  shot_target = 0.0f;
  dwell_cycles = 0U;
  reverse_phase = 0U;
  reverse_cycles = 0U;
  reverse_tries = 0U;
  reverse_target = 0.0f;
  dial_fault = false;
  last_shoot_mode = 0xFFU;
}

static void dial_shot_reset(void) {
  shot_target_valid = false;
  shot_done = false;
  shot_confirm = 0U;
  shot_settle = 0U;
  shot_cycles = 0U;
  shot_stall_cycles = 0U;
  shot_target = 0.0f;
}

static void dial_reverse_reset(void) {
  reverse_phase = 0U;
  reverse_cycles = 0U;
  reverse_target = 0.0f;
}

void shoot_speed_pid_init(void) {
  /* 拨盘由 DM4310 内部位置-速度环控制，不需要软件 PID。 */
}

bool shoot_control_is_dial_online(void) {
  return dial_online_out;
}

/* 进入反拨：从当前位置反向回抽 DIAL_REVERSE_RAD。 */
static void dial_reverse_begin(float from_pos) {
  reverse_target = from_pos - DIAL_REVERSE_RAD;
  reverse_phase = 1U;
  reverse_cycles = 0U;
}

void Shoot_Mode(void) {
  if (dial_motor == NULL) {
    dial_online_out = false;
    return;
  }

  const uint32_t now = HAL_GetTick();

  board_comm_command_t command = {0};
  const bool link = board_comm_get_command(now, &command);

  dm_motor_feedback_t fb_dial = {0};
  const bool dial_fb_ok = dm_motor_get_valid_feedback(
      dial_motor, &fb_dial, now, SHOOT_MOTOR_TIMEOUT_MS);

  if (!dm_enabled) {
    if (dm_motor_ensure_enabled(dial_motor, now, DM_MOTOR_ENABLE_RETRY_MS)) {
      dm_enabled = true;
    }
  } else if (!dm_motor_is_enabled(dial_motor)) {
    dm_enabled = false;
    LOG_WARN("发射计算", "拨盘使能丢失，重新清错/使能");
  }

  const bool dial_online =
      dm_motor_is_online(dial_motor, now, SHOOT_MOTOR_TIMEOUT_MS) &&
      dial_fb_ok && dm_motor_is_enabled(dial_motor);
  if (dial_online != dial_online_prev) {
    if (dial_online) {
      LOG_INFO("发射计算", "拨盘反馈恢复");
    } else {
      LOG_WARN("发射计算", "拨盘反馈丢失");
    }
    dial_online_prev = dial_online;
  }
  dial_online_out = dial_online;

  if (!dial_online) {
    /* 反馈/使能中断后重新建立多圈位置基准，避免恢复时把断线期间的
     * 位移当成一次普通增量。 */
    dial_pos_valid = false;
  }

  if (dial_online && dial_fb_ok) {
    const float pos = fb_dial.para.pos;
    if (!dial_pos_valid) {
      dial_pos = pos;
      dial_prev = pos;
      dial_pos_valid = true;
    } else {
      const float period = 2.0f * DM4310_MIT_PMAX;
      float delta = pos - dial_prev;
      if (delta > (period * 0.5f)) {
        delta -= period;
      } else if (delta < (-period * 0.5f)) {
        delta += period;
      }
      dial_pos += delta;
      dial_prev = pos;
    }
  }

  const bool armed = link && ((command.flags & BOARD_CMD_ARMED) != 0U);
  const bool ready =
      dm_enabled && link && armed && dial_online && dial_pos_valid &&
      ((command.flags & BOARD_CMD_FRICTION_READY) != 0U);
  uint8_t mode = armed ? command.shoot_mode : 0U;
  if (mode > 2U) {
    mode = 0U;
  }

  if (mode != last_shoot_mode) {
    if (mode == 1U) {
      LOG_INFO("发射计算", "进入单发模式");
    } else if (mode == 2U) {
      LOG_INFO("发射计算", "进入连续发射模式");
    } else {
      LOG_INFO("发射计算", "拨盘停止");
    }
    last_shoot_mode = mode;
    dial_shot_reset();
    dial_reverse_reset();
    dwell_cycles = 0U;
    reverse_tries = 0U;
    dial_fault = false;
  }

  if (!ready) {
    dial_shot_reset();
    dial_reverse_reset();
    dwell_cycles = 0U;
  }

  /* 默认保持当前位置；下面按状态改写目标位置与速度上限。 */
  float target_pos = dial_pos;
  float speed_limit = DIAL_HOLD_SPEED_RAD_S;

  if (!dial_fault && ready && (reverse_phase != 0U)) {
    /* 反拨：phase 1 回抽，phase 2 原地保持，结束后按模式恢复 */
    target_pos = reverse_target;
    speed_limit = (reverse_phase == 1U) ? DIAL_REVERSE_SPEED_RAD_S
                                       : DIAL_HOLD_SPEED_RAD_S;
    if (reverse_phase == 1U) {
      const float rev_error = reverse_target - dial_pos;
      if ((fabsf(rev_error) <= DIAL_DONE_RAD) ||
          (++reverse_cycles >= DIAL_REVERSE_MOVE_TIMEOUT_CYCLES)) {
        reverse_phase = 2U;
        reverse_cycles = 0U;
      }
    } else if (++reverse_cycles >= DIAL_REVERSE_HOLD_CYCLES) {
      dial_reverse_reset();
      dial_shot_reset();
      if (mode == 1U) {
        /* 单发卡弹：反拨后停在当前位置，必须松开扳机再打 */
        shot_done = true;
        LOG_WARN("发射计算", "单发卡弹反拨完成，松开扳机后重试");
      } else {
        /* 连发卡弹：反拨后继续下一发，重试次数在到位成功后清零 */
        shot_confirm = DIAL_CONFIRM_CYCLES;
        dwell_cycles = 0U;
        LOG_WARN("发射计算", "连发卡弹反拨完成，继续供弹");
      }
    }
  } else if (!dial_fault && ready && ((mode == 1U) || (mode == 2U))) {
    if (shot_done) {
      if (mode == 2U) {
        if (++dwell_cycles >= DIAL_CONTINUOUS_DWELL_CYCLES) {
          dwell_cycles = 0U;
          shot_done = false;
          /* 以上一发“目标位置”为基准累加，避免稳态误差逐发累积偏移 */
          const float next_target = shot_target + DIAL_STEP_RAD;
          if (shot_target_valid && isfinite(next_target)) {
            shot_target = next_target;
          } else {
            shot_target = dial_pos + DIAL_STEP_RAD;
          }
          shot_target_valid = true;
          shot_settle = 0U;
          shot_cycles = 0U;
          shot_stall_cycles = 0U;
          shot_confirm = DIAL_CONFIRM_CYCLES;
        }
      }
    } else if (!shot_target_valid) {
      if ((mode == 1U) && (shot_confirm < DIAL_CONFIRM_CYCLES)) {
        ++shot_confirm;
      } else {
        const float next_target = dial_pos + DIAL_STEP_RAD;
        if (!isfinite(next_target)) {
          shot_done = true;
          LOG_ERROR("发射计算", "拨盘目标位置非法");
        } else {
          shot_target = next_target;
          shot_target_valid = true;
          shot_settle = 0U;
          shot_cycles = 0U;
          shot_stall_cycles = 0U;
          LOG_DEBUG("发射计算", "拨盘目标已锁存");
        }
      }
    } else {
      const float error = shot_target - dial_pos;
      const bool control_ok =
          isfinite(shot_target) && isfinite(dial_pos) && isfinite(error);
      if (!control_ok) {
        shot_done = true;
        shot_confirm = 0U;
        LOG_ERROR("发射计算", "拨盘位置控制量非法");
      } else {
        const bool at_target =
            (fabsf(error) <= DIAL_DONE_RAD) &&
            (fabsf(fb_dial.para.vel) <= DIAL_STOP_RAD_S);
        if (at_target) {
          shot_stall_cycles = 0U;
          if (shot_settle < DIAL_SETTLE_CYCLES) {
            ++shot_settle;
          }
          if (shot_settle >= DIAL_SETTLE_CYCLES) {
            shot_done = true;
            reverse_tries = 0U;
            LOG_DEBUG("发射计算", "拨盘到位并停稳");
          }
        } else {
          shot_settle = 0U;
          ++shot_cycles;

          /* 起转宽限后，位置误差大且实际转速低，累计卡弹确认 */
          if ((shot_cycles > DIAL_JAM_GRACE_CYCLES) &&
              (fabsf(error) > DIAL_JAM_ERR_RAD) &&
              (fabsf(fb_dial.para.vel) < DIAL_JAM_VEL_RAD_S)) {
            if (shot_stall_cycles < 0xFFFFU) {
              ++shot_stall_cycles;
            }
          } else {
            shot_stall_cycles = 0U;
          }

          const bool jam =
              (shot_stall_cycles >= DIAL_JAM_CONFIRM_CYCLES) ||
              ((float)shot_cycles * SHOOT_DT_S * 1000.0f >=
               (float)DIAL_TIMEOUT_MS);
          if (jam) {
            if (reverse_tries >= DIAL_REVERSE_MAX_TRIES) {
              dial_fault = true;
              shot_done = true;
              LOG_ERROR("发射计算",
                        "拨盘连续卡弹，反拨 %u 次无效，锁定停机",
                        (unsigned)reverse_tries);
            } else {
              ++reverse_tries;
              dial_reverse_begin(dial_pos);
              LOG_WARN("发射计算", "检测到拨盘卡弹，开始反拨（第 %u 次）",
                       (unsigned)reverse_tries);
            }
          }
        }
      }
    }

    if (reverse_phase != 0U) {
      target_pos = reverse_target;
      speed_limit = DIAL_REVERSE_SPEED_RAD_S;
    } else if (shot_target_valid && !shot_done) {
      target_pos = shot_target;
      speed_limit = DIAL_SPEED_RAD_S;
    }
  }

  /* POS_VEL：目标位置为绝对角度，v_des 为运动过程最大绝对速度。 */
  if (dm_enabled && dial_fb_ok && dial_pos_valid) {
    const float command_pos = fb_dial.para.pos + (target_pos - dial_pos);
    dm_motor_set_pos_vel(dial_motor, command_pos, speed_limit);
  }
}

#endif
