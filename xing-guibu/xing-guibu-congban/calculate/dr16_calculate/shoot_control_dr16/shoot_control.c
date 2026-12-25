/**
 * @file shoot_control.c
 * @brief 从板拨盘发射控制实现（DM4310 POS_VEL 多圈连续位置控制、单发/连发与卡弹反拨）。
 */
#include "shoot_control.h"

#include <math.h>
#include <stdbool.h>

#include "FreeRTOS.h"
#include "task.h"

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
  (6.283185307179586f / (float)DIAL_HOLES) /* 30 deg/发，待实车拨盘节距与转向标定 */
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
static bool dial_online_out;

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
  taskENTER_CRITICAL();
  dial_online_out = false;
  taskEXIT_CRITICAL();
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

bool shoot_control_is_dial_online(void) {
  taskENTER_CRITICAL();
  const bool online = dial_online_out;
  taskEXIT_CRITICAL();
  return online;
}

/* 进入反拨：从当前连续多圈位置反向回抽 DIAL_REVERSE_RAD。 */
static void dial_reverse_begin(float from_pos) {
  reverse_target = from_pos - DIAL_REVERSE_RAD;
  reverse_phase = 1U;
  reverse_cycles = 0U;
}

void Shoot_Mode(void) {
  if (dial_motor == NULL) {
    taskENTER_CRITICAL();
    dial_online_out = false;
    taskEXIT_CRITICAL();
    return;
  }

  const uint32_t now = HAL_GetTick();

  board_comm_command_t command = {0};
  const bool link = board_comm_get_command(now, &command);

  dm_motor_feedback_t fb_dial = {0};
  const bool dial_fb_ok = dm_motor_get_valid_feedback(
      dial_motor, &fb_dial, now, SHOOT_MOTOR_TIMEOUT_MS);
  const bool dial_enabled_now =
      dial_fb_ok && (fb_dial.para.state == DM_MOTOR_STATE_ENABLED);

  if (!dm_enabled) {
    if (dm_motor_ensure_enabled(dial_motor, now, DM_MOTOR_ENABLE_RETRY_MS) &&
        dial_fb_ok) {
      dm_enabled = true;
      LOG_INFO("发射计算", "拨盘已使能（POS_VEL 模式）");
    }
  } else if (!dial_enabled_now) {
    dm_enabled = false;
    LOG_WARN("发射计算", "拨盘反馈超时或使能丢失，重新清错/使能");
    (void)dm_motor_ensure_enabled(dial_motor, now, DM_MOTOR_ENABLE_RETRY_MS);
  }

  const bool dial_online = dm_enabled && dial_enabled_now;
  if (dial_online != dial_online_prev) {
    if (dial_online) {
      LOG_INFO("发射计算", "拨盘反馈恢复");
    } else {
      LOG_WARN("发射计算", "拨盘反馈丢失");
    }
    dial_online_prev = dial_online;
  }
  taskENTER_CRITICAL();
  dial_online_out = dial_online;
  taskEXIT_CRITICAL();

  /* 直接采用 dm_motor_ctrl 在每帧反馈中展开的连续多圈位置 fb_dial.total_pos：
   * DM4310 的 POS_VEL 模式接收 32-bit IEEE-754 连续多圈绝对位置，直接下发连续
   * target_pos 可避免跨过 ±PMAX(12.5 rad，约 24 发) 时因 fb_dial.para.pos 回绕导致
   * 目标位置倒退 25 rad (~4 圈) 的暴走。要求电机驱动器 PMAX 与 DM4310_MIT_PMAX 一致。 */
  const bool dial_pos_valid = dial_online && isfinite(fb_dial.total_pos);
  const float dial_pos = dial_pos_valid ? fb_dial.total_pos : 0.0f;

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

  /* 默认保持当前连续位置；下面按状态改写目标位置与速度上限。 */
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
          /* 以上一发“目标位置”为基准累加，避免稳态误差逐发累积偏移 */
          const float next_target = shot_target_valid
                                        ? (shot_target + DIAL_STEP_RAD)
                                        : (dial_pos + DIAL_STEP_RAD);
          if (isfinite(next_target)) {
            shot_done = false;
            shot_target = next_target;
            shot_target_valid = true;
            shot_settle = 0U;
            shot_cycles = 0U;
            shot_stall_cycles = 0U;
            shot_confirm = DIAL_CONFIRM_CYCLES;
          } else {
            shot_target_valid = false;
            shot_done = true;
            LOG_ERROR("发射计算", "连发拨盘目标位置非法");
          }
        }
      }
    } else if (!shot_target_valid) {
      if ((mode == 1U) && (shot_confirm < DIAL_CONFIRM_CYCLES)) {
        ++shot_confirm;
      } else {
        const float next_target = dial_pos + DIAL_STEP_RAD;
        if (!isfinite(next_target)) {
          shot_target_valid = false;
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
        shot_target_valid = false;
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

  /* POS_VEL：直接下发连续多圈绝对位置 target_pos，v_des 为运动过程最大绝对速度。 */
  if (dm_enabled && dial_fb_ok && dial_pos_valid && isfinite(target_pos)) {
    (void)dm_motor_set_pos_vel(dial_motor, target_pos, speed_limit);
  }
}
