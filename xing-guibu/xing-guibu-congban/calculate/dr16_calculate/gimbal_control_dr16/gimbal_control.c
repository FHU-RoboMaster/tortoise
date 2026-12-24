/**
 * @file gimbal_control.c
 * @brief 云台控制实现（DR16 遥控器，双板角色区分）。
 *
 * 主板：YAW 使用 IMU 世界角外环 + 世界角速度 PI 内环，输出力矩经 CAN3 下发；
 *       小 pitch 使用 IMU pitch 角度外环 + 角速度 PI 内环，本地输出 MIT 力矩；
 *       大 pitch 保持 POS_VEL 固定位点，小 pitch 折叠/保持使用编码器位置环。
 * 从板：接收主板 YAW 力矩，以 DM4310 MIT 力矩模式执行；编码器用于相对角、
 *       折叠回正、底盘跟随和主板上失联时的本地关节保持。
 */
#include "gimbal_control.h"

#include <math.h>
#include <stdbool.h>

#include "FreeRTOS.h"
#include "task.h"

#include "comp_utils.h"

#define GIMBAL_DT_S (0.002f)
#define GIMBAL_MOTOR_TIMEOUT_MS (20U)
#define GIMBAL_YAW_RATE_LIMIT (4.0f) /* 期望世界 YAW 角速度上限，rad/s */
#define GIMBAL_PITCH_RATE_LIMIT (3.0f)

#ifdef BOARD_IS_MAIN
#include "board_comm.h"
#include "bsp_log.h"
#include "can_device.h"
#include "dm_motor_ctrl.h"
#include "dm_motor_drv.h"
#include "dr16.h"
#include "imu_rs485.h"
#include "main.h"
#include "pid_location.h"

extern DR16_t *dr16;
extern IMU485_t *imu_485_device;

#define PI_F (3.14159265358979f)
#define DEG_TO_RAD (PI_F / 180.0f)
#define GIMBAL_IMU_TIMEOUT_MS (30U)
#define VISION_TARGET_TIMEOUT_MS (100U)

/* YAW 世界角外环：世界角误差 -> 目标世界角速度。 */
#define YAW_ANGLE_KP (8.0f)
/* YAW 世界角速度内环：力矩 = PI(目标世界角速度 - 实测世界角速度)。 */
#define YAW_RATE_KP (0.5f)
#define YAW_RATE_KI (1.0f)
#define YAW_RATE_INTEGRAL_LIMIT (1.0f)
#define YAW_TORQUE_MAX (3.0f)

/* 小 pitch 正常瞄准：IMU pitch 角度外环 + IMU pitch 角速度 PI 内环，输出 MIT 力矩。 */
#define PITCH_ANGLE_KP (10.0f)
#define PITCH_RATE_KP (0.5f)
#define PITCH_RATE_KI (1.0f)
#define PITCH_RATE_INTEGRAL_LIMIT (1.0f)
#define PITCH_TORQUE_MAX (3.0f)
#define YAW_STICK_RATE (3.0f)
#define PITCH_STICK_RATE (2.0f)
#define PITCH_TARGET_MIN_RAD (-0.6f)
#define PITCH_TARGET_MAX_RAD (0.9f)
#define PITCH_SOFT_ZONE_RAD (0.0872665f) /* 5° 软限位缓冲 */

/* 小 pitch 重力前馈（N·m）。初值为 0，实车按姿态-保持力矩辨识后填入；
 * 若存在弹簧/配重/回正力矩，可同时调整 SIN/CONST 项。 */
#define PITCH_GRAV_COS (0.0f)
#define PITCH_GRAV_SIN (0.0f)
#define PITCH_GRAV_CONST (0.0f)
#define PITCH_GRAV_MAX (2.0f)
#define PITCH_GRAV_MARGIN_RAD (0.0349066f) /* 超出软限位后的衰减裕度，2° */
#define PITCH_VEL_FF (0.0f)                /* 目标角速度 -> 力矩前馈，实车辨识 */

#define IMU_YAW_SIGN (1.0f)
#define IMU_PITCH_SIGN (1.0f)
#define YAW_STICK_SIGN (1.0f)
#define YAW_TORQUE_SIGN (1.0f)
#define PITCH_STICK_SIGN (1.0f)
#define PITCH_TORQUE_SIGN (1.0f)

/* 大 pitch 只有直立/折叠两态，直接用两个编码器位点定位（DM4310 绝对位置，rad）。
 * 下面为预估值，调试时填入两种状态的真实编码器值。 */
#define BIG_UPRIGHT_POS_RAD (0.0f)
#define BIG_FOLD_POS_RAD (-1.0f)
#define BIG_FOLD_SPEED_RAD_S (1.0f)
#define BIG_FOLD_TOL_RAD (0.05f)
#define FOLD_ALIGN_TOL_RAD (0.05f) /* YAW 回正到位阈值，约 3° */
#define FOLD_STATE_TIMEOUT_MS (5000U) /* 折叠/展开阶段长时间无进展的报错阈值 */

/* 小 pitch 折叠/展开：同样直接使用两个固定编码器位点（DM4310 绝对位置，rad），
 * 与大 pitch 对称，不再动态记忆展开前位置。下面为预估值，调试时填入真实值。 */
#define SMALL_FOLD_POS_RAD (0.0f)
#define SMALL_UPRIGHT_POS_RAD (1.0f) /* 预估值；故意与折叠位不同，未标定时不会误判为已展开 */
#define SMALL_FOLD_SPEED_RAD_S (1.0f)
#define SMALL_UPRIGHT_TOL_RAD (0.05f) /* 小 pitch 展开到位容差，约 3° */

/* 小 pitch 折叠/展开与失联保持：编码器位置 P + 速度 PI -> MIT 力矩。 */
#define SMALL_FOLD_POS_KP (2.0f)
#define SMALL_FOLD_VEL_KP (0.5f)
#define SMALL_FOLD_VEL_KI (1.0f)
#define SMALL_FOLD_VEL_INTEGRAL_LIMIT (1.0f)
#define SMALL_FOLD_TORQUE_MAX (2.0f)
/* IMU 失效时用于重力前馈的编码器->pitch 近似映射，实车标定后填写。 */
#define SMALL_PITCH_ENC_TO_IMU_SIGN (1.0f)
#define SMALL_PITCH_ENC_TO_IMU_OFFSET_RAD (0.0f)

#if BSP_LOG_ENABLED
/* 调试：大 pitch 稳定时打印编码器位置，便于读出直立/折叠两个位点。 */
#define BIG_POS_LOG_INTERVAL_MS (500U)
#define BIG_POS_LOG_VEL_RAD_S (0.05f)
/* 调试：YAW 双环运行时每 100 ms 打印目标/实测/角速度/力矩，便于标定符号与增益。 */
#define YAW_DEBUG_LOG_INTERVAL_MS (100U)
/* 调试：小 pitch 双环/折叠/保持每 100 ms 打印目标、实际、角速度、力矩和模式。 */
#define PITCH_DEBUG_LOG_INTERVAL_MS (100U)
#endif

/* 折叠/收车时序状态机。 */
typedef enum {
  GIMBAL_FOLD_IDLE = 0,    /* 正常：按左/右开关工作 */
  GIMBAL_FOLD_ALIGNING,    /* 折叠前：切跟随把 YAW 回正到位 */
  GIMBAL_FOLD_FOLDING,     /* 收云台：大、小 pitch 折叠、云台失活、停火 */
  GIMBAL_FOLD_UNFOLD_WAIT, /* 展开中：等大、小 pitch 都到位再恢复 */
} gimbal_fold_state_e;

static motor_t *big_pitch;
static motor_t *small_pitch;
static gimbal_fold_state_e fold_state;
static volatile bool fold_seq_active_out;
static bool dm_enabled;
static float big_target;
static bool have_target;
static uint32_t fold_state_tick;
static bool fold_timeout_logged;
static float yaw_target;
static float pitch_target;

typedef enum {
  SMALL_PITCH_HOLD = 0U,
  SMALL_PITCH_AIM = 1U,
  SMALL_PITCH_FOLD = 2U,
} small_pitch_mode_e;

static small_pitch_mode_e small_pitch_mode;
static small_pitch_mode_e small_pitch_mode_prev;
static float small_pitch_hold_pos;
static bool small_pitch_hold_valid;
#if BSP_LOG_ENABLED
static uint32_t big_pos_log_tick;
static uint32_t yaw_debug_log_tick;
static uint32_t pitch_debug_log_tick;
#endif
static bool imu_online_prev;
static bool vision_target_valid;
static uint32_t vision_target_tick;
static float vision_yaw_target;
static float vision_pitch_target;
static float vision_yaw_rate_ff;
static float vision_pitch_rate_ff;
static volatile bool gimbal_active_out;
static volatile float yaw_rate_out;
static volatile float yaw_torque_out;
static PIDInstance yaw_rate_pid;
static bool yaw_active_prev;
static PIDInstance pitch_rate_pid;
static PIDInstance small_pitch_fold_vel_pid;
static float small_pitch_torque;

void gimbal_control_init(void) {
  big_pitch = can_device_get_pitch_big();
  small_pitch = can_device_get_pitch_small();
  dm_enabled = false;
  big_target = 0.0f;
  have_target = false;
  yaw_target = 0.0f;
  pitch_target = 0.0f;
  small_pitch_mode = SMALL_PITCH_HOLD;
  small_pitch_mode_prev = SMALL_PITCH_HOLD;
  small_pitch_hold_pos = 0.0f;
  small_pitch_hold_valid = false;
  small_pitch_torque = 0.0f;
#if BSP_LOG_ENABLED
  big_pos_log_tick = 0U;
  yaw_debug_log_tick = 0U;
  pitch_debug_log_tick = 0U;
#endif
  imu_online_prev = false;
  fold_state = GIMBAL_FOLD_IDLE;
  fold_state_tick = 0U;
  fold_timeout_logged = false;
  yaw_active_prev = false;
  PIDInit(&yaw_rate_pid, YAW_RATE_KP, YAW_RATE_KI, 0.0f, YAW_TORQUE_MAX,
          YAW_RATE_INTEGRAL_LIMIT, 0.0f, PID_Integral_Limit, 0.0f, 0.0f, 0.0f,
          0.0f);
  PIDInit(&pitch_rate_pid, PITCH_RATE_KP, PITCH_RATE_KI, 0.0f,
          PITCH_TORQUE_MAX, PITCH_RATE_INTEGRAL_LIMIT, 0.0f,
          PID_Integral_Limit, 0.0f, 0.0f, 0.0f, 0.0f);
  PIDInit(&small_pitch_fold_vel_pid, SMALL_FOLD_VEL_KP, SMALL_FOLD_VEL_KI,
          0.0f, SMALL_FOLD_TORQUE_MAX, SMALL_FOLD_VEL_INTEGRAL_LIMIT, 0.0f,
          PID_Integral_Limit, 0.0f, 0.0f, 0.0f, 0.0f);

  taskENTER_CRITICAL();
  vision_target_valid = false;
  vision_target_tick = 0U;
  vision_yaw_target = 0.0f;
  vision_pitch_target = 0.0f;
  vision_yaw_rate_ff = 0.0f;
  vision_pitch_rate_ff = 0.0f;
  gimbal_active_out = false;
  yaw_rate_out = 0.0f;
  yaw_torque_out = 0.0f;
  fold_seq_active_out = false;
  taskEXIT_CRITICAL();
}

void control_set_vision_target_ex(float yaw_rad, float pitch_rad,
                                  float yaw_rate_rad_s,
                                  float pitch_rate_rad_s) {
  if (!isfinite(yaw_rad) || !isfinite(pitch_rad) ||
      !isfinite(yaw_rate_rad_s) || !isfinite(pitch_rate_rad_s)) {
    return;
  }
  float normalized_yaw = yaw_rad;
  circle_add(&normalized_yaw, 0.0f, M_2PI);

  taskENTER_CRITICAL();
  vision_yaw_target = normalized_yaw;
  vision_pitch_target = pitch_rad;
  vision_yaw_rate_ff = yaw_rate_rad_s;
  vision_pitch_rate_ff = pitch_rate_rad_s;
  vision_target_tick = HAL_GetTick();
  vision_target_valid = true;
  taskEXIT_CRITICAL();
}

void control_set_vision_target(float yaw_rad, float pitch_rad) {
  control_set_vision_target_ex(yaw_rad, pitch_rad, 0.0f, 0.0f);
}

bool gimbal_control_is_active(void) {
  taskENTER_CRITICAL();
  const bool active = gimbal_active_out;
  taskEXIT_CRITICAL();
  return active;
}

float gimbal_control_get_yaw_rate(void) {
  taskENTER_CRITICAL();
  const float rate = yaw_rate_out;
  taskEXIT_CRITICAL();
  return rate;
}

float gimbal_control_get_yaw_torque(void) {
  taskENTER_CRITICAL();
  const float torque = yaw_torque_out;
  taskEXIT_CRITICAL();
  return torque;
}

bool gimbal_control_fold_seq_active(void) {
  taskENTER_CRITICAL();
  const bool active = fold_seq_active_out;
  taskEXIT_CRITICAL();
  return active;
}

/** 小 pitch 目标增量软限位：接近限位时对继续压向限位的增量线性减速。 */
static float gimbal_apply_pitch_soft_limit_rad(float target, float delta) {
  if (delta > 0.0f) {
    const float dist = PITCH_TARGET_MAX_RAD - target;
    if (dist <= 0.0f) {
      return 0.0f;
    }
    if (dist < PITCH_SOFT_ZONE_RAD) {
      return delta * (dist / PITCH_SOFT_ZONE_RAD);
    }
  } else if (delta < 0.0f) {
    const float dist = target - PITCH_TARGET_MIN_RAD;
    if (dist <= 0.0f) {
      return 0.0f;
    }
    if (dist < PITCH_SOFT_ZONE_RAD) {
      return delta * (dist / PITCH_SOFT_ZONE_RAD);
    }
  }
  return delta;
}

/** 小 pitch 重力/弹簧前馈力矩（控制坐标系，N·m）。
 * limit_cut 仅用于正常瞄准：超出软限位且前馈仍指向限位外侧时衰减。
 * 折叠/保持/IMU 失效时不做该方向的切除，避免重力轴突然掉力矩。 */
static float gimbal_calc_pitch_gravity_ff(float actual_pitch,
                                          bool limit_cut) {
  if (!isfinite(actual_pitch)) {
    return 0.0f;
  }
  float ff = PITCH_GRAV_COS * cosf(actual_pitch) +
             PITCH_GRAV_SIN * sinf(actual_pitch) + PITCH_GRAV_CONST;
  clampf(&ff, -PITCH_GRAV_MAX, PITCH_GRAV_MAX);
  if (!limit_cut) {
    return ff;
  }

  const float margin = PITCH_GRAV_MARGIN_RAD;
  if ((ff > 0.0f) && (actual_pitch > PITCH_TARGET_MAX_RAD)) {
    const float overshoot = actual_pitch - PITCH_TARGET_MAX_RAD;
    if ((margin <= 0.0f) || (overshoot >= margin)) {
      return 0.0f;
    }
    ff *= (1.0f - (overshoot / margin));
  } else if ((ff < 0.0f) && (actual_pitch < PITCH_TARGET_MIN_RAD)) {
    const float overshoot = PITCH_TARGET_MIN_RAD - actual_pitch;
    if ((margin <= 0.0f) || (overshoot >= margin)) {
      return 0.0f;
    }
    ff *= (1.0f - (overshoot / margin));
  }
  return ff;
}

void Gimbal_Mode(void) {
  if ((big_pitch == NULL) || (small_pitch == NULL)) {
    taskENTER_CRITICAL();
    gimbal_active_out = false;
    yaw_rate_out = 0.0f;
    yaw_torque_out = 0.0f;
    fold_seq_active_out = false;
    taskEXIT_CRITICAL();
    return;
  }

  const uint32_t now = HAL_GetTick();

  board_comm_status_t peer = {0};
  const bool link = board_comm_get_status(now, &peer);
  const bool yaw_ok = link && ((peer.flags & BOARD_STATUS_YAW_ONLINE) != 0U);

  const bool rc_ok = DR16_CommandValid(dr16);
  const cmd_rc_t *rc = rc_ok ? &dr16->dr16_cmd : NULL;
  const bool left_mid = rc_ok && (rc->sw_l == CMD_SW_MID);
  const bool left_down = rc_ok && (rc->sw_l == CMD_SW_DOWN);
  const bool armed = left_mid || left_down;
  const bool right_up = rc_ok && (rc->sw_r == CMD_SW_UP);
  const bool right_mid = rc_ok && (rc->sw_r == CMD_SW_MID);
  const bool right_down = rc_ok && (rc->sw_r == CMD_SW_DOWN);
  const bool vision_sw = armed && right_up;
  const bool manual_sw = armed && right_mid;
  const bool normal_sw = vision_sw || manual_sw;
  const bool fold_req = armed && right_down;

  /* 从板回传的 YAW 相对角度，用于判定"回正到位"能否收云台。 */
  const bool peer_yaw_angle_ok =
      link && ((peer.flags & BOARD_STATUS_YAW_ONLINE) != 0U) &&
      ((peer.flags & BOARD_STATUS_YAW_ANGLE_VALID) != 0U) &&
      isfinite(peer.yaw_angle);
  const float peer_yaw_angle = peer_yaw_angle_ok ? peer.yaw_angle : 0.0f;

  dm_motor_feedback_t fb_big = {0};
  dm_motor_feedback_t fb_small = {0};
  const bool big_fb_ok = dm_motor_get_valid_feedback(
      big_pitch, &fb_big, now, GIMBAL_MOTOR_TIMEOUT_MS);
  const bool small_fb_ok = dm_motor_get_valid_feedback(
      small_pitch, &fb_small, now, GIMBAL_MOTOR_TIMEOUT_MS);

  if (!dm_enabled) {
    if (big_fb_ok && small_fb_ok) {
      /* 未使能期间持续跟踪大 pitch 当前位置，使能瞬间不会以旧目标猛冲。 */
      big_target = fb_big.para.pos;
    }
    /* 即使反馈暂时缺失也继续限速尝试恢复，避免故障后电机不再回帧时永久停用。 */
    const bool big_enabled = dm_motor_ensure_enabled(
        big_pitch, now, DM_MOTOR_ENABLE_RETRY_MS);
    const bool small_enabled = dm_motor_ensure_enabled(
        small_pitch, now, DM_MOTOR_ENABLE_RETRY_MS);
    if (big_enabled && small_enabled && big_fb_ok && small_fb_ok) {
      dm_enabled = true;
      LOG_INFO("云台计算", "大/小 pitch 已使能");
    }
  } else if (!big_fb_ok || !small_fb_ok ||
             !dm_motor_is_enabled(big_pitch) ||
             !dm_motor_is_enabled(small_pitch)) {
    /* 反馈超时或状态码不为使能：停止下发，恢复后重新建立位置目标。 */
    dm_enabled = false;
    LOG_WARN("云台计算", "大/小 pitch 反馈超时或使能丢失，重新清错/使能");
  }

  const bool big_online =
      big_fb_ok && dm_motor_is_enabled(big_pitch);
  const bool small_online =
      small_fb_ok && dm_motor_is_enabled(small_pitch);

  const bool upright_at =
      big_fb_ok && big_online && dm_enabled &&
      (fabsf(fb_big.para.pos - BIG_UPRIGHT_POS_RAD) <= BIG_FOLD_TOL_RAD);

  /* ================= 折叠/收车时序状态机 =================
   * IDLE --折叠请求且YAW未回正--> ALIGNING --回正到位--> FOLDING
   *      --折叠请求释放--> UNFOLD_WAIT --大、小pitch都到位--> IDLE
   * 回正借助底盘跟随完成：切跟随、停固定自转，底盘边转边允许平移。
   * !armed 时不重置本状态机，保留当前阶段；重新 armed 后按当前开关、
   * 当前位置与固定位点继续判断。 */
  /* 小 pitch 展开到位：与大 pitch 对称，使用固定直立位点判定。 */
  const bool small_unfold_done =
      small_fb_ok && small_online &&
      (fabsf(fb_small.para.pos - SMALL_UPRIGHT_POS_RAD) <=
       SMALL_UPRIGHT_TOL_RAD);

  const gimbal_fold_state_e prev_fold_state = fold_state;
  /* !armed 时保留 fold_state（记录被中断的阶段），不直接跳 IDLE；
   * 重新解锁后按当前开关、当前位置与固定位点决定继续折叠还是展开。 */
  if (armed) {
    switch (fold_state) {
      case GIMBAL_FOLD_IDLE:
        if (fold_req) {
          /* 小陀螺档即使 YAW 恰好经过零点，也不能直接开始收云台：
           * 必须先进入 ALIGNING，让底盘停自转并切入跟随。 */
          fold_state =
              (!left_down && peer_yaw_angle_ok &&
               (fabsf(peer_yaw_angle) <= FOLD_ALIGN_TOL_RAD))
                  ? GIMBAL_FOLD_FOLDING
                  : GIMBAL_FOLD_ALIGNING;
        }
        break;
      case GIMBAL_FOLD_ALIGNING:
        if (!fold_req) {
          fold_state = GIMBAL_FOLD_IDLE;
        } else if (peer_yaw_angle_ok &&
                   (fabsf(peer_yaw_angle) <= FOLD_ALIGN_TOL_RAD)) {
          fold_state = GIMBAL_FOLD_FOLDING;
        }
        break;
      case GIMBAL_FOLD_FOLDING:
        if (!fold_req) {
          /* 若当前位置已回到直立位，直接结束；否则继续展开。 */
          fold_state = (upright_at && small_unfold_done)
                           ? GIMBAL_FOLD_IDLE
                           : GIMBAL_FOLD_UNFOLD_WAIT;
        }
        break;
      case GIMBAL_FOLD_UNFOLD_WAIT:
        if (fold_req) {
          fold_state = GIMBAL_FOLD_FOLDING;
        } else if (upright_at && small_unfold_done) {
          fold_state = GIMBAL_FOLD_IDLE;
        }
        break;
      default:
        fold_state = GIMBAL_FOLD_IDLE;
        break;
    }
  }
  const bool fold_seq_active =
      armed && (fold_state != GIMBAL_FOLD_IDLE);
  const bool fold_goal = (fold_state == GIMBAL_FOLD_FOLDING);
  if (fold_state != prev_fold_state) {
    switch (fold_state) {
      case GIMBAL_FOLD_IDLE:
        LOG_INFO("云台计算", "折叠流程结束，恢复正常");
        break;
      case GIMBAL_FOLD_ALIGNING:
        LOG_INFO("云台计算", "折叠前回正：切跟随");
        break;
      case GIMBAL_FOLD_FOLDING:
        LOG_INFO("云台计算", "YAW 已回正，开始收云台");
        break;
      case GIMBAL_FOLD_UNFOLD_WAIT:
        LOG_INFO("云台计算", "展开云台，等待大、小 pitch 到位");
        break;
    }
    fold_state_tick = now;
    fold_timeout_logged = false;
  }
  if ((fold_state != GIMBAL_FOLD_IDLE) && !fold_timeout_logged &&
      ((uint32_t)(now - fold_state_tick) >= FOLD_STATE_TIMEOUT_MS)) {
    fold_timeout_logged = true;
    LOG_ERROR("云台计算", "折叠状态 %u 长时间无进展，检查 YAW 回正与电机反馈",
              (unsigned)fold_state);
  }
  /* 仅 IDLE 正常档与 ALIGNING 阶段允许云台激活；FOLDING/UNFOLD_WAIT
   * 期间保持失活，直到大、小 pitch 都回到展开位。 */
  const bool acting_normal =
      armed && (((fold_state == GIMBAL_FOLD_IDLE) && normal_sw) ||
                (fold_state == GIMBAL_FOLD_ALIGNING));

  /* 调试：大 pitch 稳定（速度接近 0）时每 500 ms 打印编码器位置，
   * 用于读出直立/折叠两个位点的实测值（需 Debug 构建才有日志输出）。 */
#if BSP_LOG_ENABLED
  if (big_fb_ok) {
    if (fabsf(fb_big.para.vel) > BIG_POS_LOG_VEL_RAD_S) {
      big_pos_log_tick = now; /* 运动中重新计时 */
    } else if ((uint32_t)(now - big_pos_log_tick) >= BIG_POS_LOG_INTERVAL_MS) {
      char pos_str[24];
      if (Float2StrN(pos_str, sizeof(pos_str), fb_big.para.pos) > 0) {
        LOG_INFO("大pitch编码器", "pos=%s state=%u", pos_str,
                 (unsigned)fold_state);
      }
      big_pos_log_tick = now;
    }
  }
#endif

  if (dm_enabled) {
    if (!big_online) {
      const float hold_pos = big_fb_ok ? fb_big.para.pos : big_target;
      dm_motor_set_pos_vel(big_pitch, hold_pos, BIG_FOLD_SPEED_RAD_S);
    } else {
      if (!rc_ok || !armed) {
        big_target = fb_big.para.pos;
      } else {
        const float big_goal =
            fold_goal ? BIG_FOLD_POS_RAD : BIG_UPRIGHT_POS_RAD;
        const float step = BIG_FOLD_SPEED_RAD_S * GIMBAL_DT_S;
        if (big_goal > (big_target + step)) {
          big_target += step;
        } else if (big_goal < (big_target - step)) {
          big_target -= step;
        } else {
          big_target = big_goal;
        }
      }
      dm_motor_set_pos_vel(big_pitch, big_target, BIG_FOLD_SPEED_RAD_S);
    }
  }

  const bool normal_ready =
      dm_enabled && big_online && small_online && acting_normal && upright_at;

  IMU485_t *imu = imu_485_device;
  const bool imu_ok =
      (imu != NULL) && imu->online_ &&
      ((imu->meta.valid & (IMU485_VALID_EULER | IMU485_VALID_GYRO)) ==
       (IMU485_VALID_EULER | IMU485_VALID_GYRO)) &&
      isfinite(imu->data.yaw) && isfinite(imu->data.pitch) &&
      isfinite(imu->data.roll) && isfinite(imu->data.gyro[1]) &&
      isfinite(imu->data.gyro[2]) &&
      ((uint32_t)(now - imu->meta.t_euler_ms) <= GIMBAL_IMU_TIMEOUT_MS) &&
      ((uint32_t)(now - imu->meta.t_gyro_ms) <= GIMBAL_IMU_TIMEOUT_MS) &&
      !imu_485_is_stale(imu, now, GIMBAL_IMU_TIMEOUT_MS);
  if (imu_ok != imu_online_prev) {
    if (imu_ok) {
      LOG_INFO("云台计算", "IMU 姿态恢复");
    } else {
      LOG_WARN("云台计算", "IMU 离线或姿态/角速度非法");
    }
    imu_online_prev = imu_ok;
  }
  const float imu_yaw =
      imu_ok ? imu->data.yaw * DEG_TO_RAD * IMU_YAW_SIGN : 0.0f;
  const float imu_pitch =
      imu_ok ? imu->data.pitch * DEG_TO_RAD * IMU_PITCH_SIGN : 0.0f;

  /* IMU 通常随 pitch 倾斜：把体轴角速度投影到世界坐标。
   * ZYX 欧拉角：ψ_dot = (q*sinφ + r*cosφ) / cosθ，
   *              θ_dot = q*cosφ - r*sinφ。 */
  float imu_yaw_rate = 0.0f;
  float imu_pitch_rate = 0.0f;
  bool imu_rate_ok = false;
  if (imu_ok) {
    const float roll_rad = imu->data.roll * DEG_TO_RAD;
    const float pitch_rad = imu->data.pitch * DEG_TO_RAD;
    float cos_pitch = cosf(pitch_rad);
    if (fabsf(cos_pitch) < 0.2f) {
      cos_pitch = (cos_pitch >= 0.0f) ? 0.2f : -0.2f;
    }
    const float yaw_rate_world =
        (imu->data.gyro[1] * sinf(roll_rad) +
         imu->data.gyro[2] * cosf(roll_rad)) /
        cos_pitch;
    const float pitch_rate_world =
        imu->data.gyro[1] * cosf(roll_rad) -
        imu->data.gyro[2] * sinf(roll_rad);
    imu_rate_ok = isfinite(yaw_rate_world) && isfinite(pitch_rate_world);
    imu_yaw_rate = imu_rate_ok ? (yaw_rate_world * IMU_YAW_SIGN) : 0.0f;
    imu_pitch_rate =
        imu_rate_ok ? (pitch_rate_world * IMU_PITCH_SIGN) : 0.0f;
  }
  const bool imu_state_ok = imu_ok && imu_rate_ok;

  const bool gimbal_active =
      normal_ready && imu_state_ok && link && yaw_ok;
  float yaw_rate = 0.0f;
  float pitch_rate = 0.0f;

  if (gimbal_active) {
    float yaw_ff = 0.0f;
    float pitch_ff = 0.0f;

    if (!have_target) {
      yaw_target = imu_yaw;
      circle_add(&yaw_target, 0.0f, M_2PI);
      pitch_target = imu_pitch;
      have_target = true;
    }

    if (vision_sw) {
      bool target_valid;
      uint32_t target_tick;
      float target_yaw;
      float target_pitch;
      float target_yaw_rate;
      float target_pitch_rate;
      taskENTER_CRITICAL();
      target_valid = vision_target_valid;
      target_tick = vision_target_tick;
      target_yaw = vision_yaw_target;
      target_pitch = vision_pitch_target;
      target_yaw_rate = vision_yaw_rate_ff;
      target_pitch_rate = vision_pitch_rate_ff;
      taskEXIT_CRITICAL();
      if (target_valid &&
          ((uint32_t)(now - target_tick) <= VISION_TARGET_TIMEOUT_MS)) {
        yaw_target = target_yaw;
        pitch_target = target_pitch;
        yaw_ff = target_yaw_rate;
        pitch_ff = target_pitch_rate;
      }
    } else if (manual_sw) {
      yaw_ff = rc->ch.r.x * YAW_STICK_RATE * YAW_STICK_SIGN;
      pitch_ff = rc->ch.r.y * PITCH_STICK_RATE * PITCH_STICK_SIGN;
      circle_add(&yaw_target, yaw_ff * GIMBAL_DT_S, M_2PI);
      const float pitch_delta =
          gimbal_apply_pitch_soft_limit_rad(pitch_target,
                                            pitch_ff * GIMBAL_DT_S);
      pitch_target += pitch_delta;
    }

    clampf(&pitch_target, PITCH_TARGET_MIN_RAD, PITCH_TARGET_MAX_RAD);

    yaw_rate =
        YAW_ANGLE_KP * circle_error(yaw_target, imu_yaw, M_2PI) + yaw_ff;
    pitch_rate =
        PITCH_ANGLE_KP * (pitch_target - imu_pitch) + pitch_ff;
    yaw_rate = abs_clampf(yaw_rate, GIMBAL_YAW_RATE_LIMIT);
    pitch_rate = abs_clampf(pitch_rate, GIMBAL_PITCH_RATE_LIMIT);
    if (!isfinite(yaw_rate) || !isfinite(pitch_rate)) {
      yaw_rate = 0.0f;
      pitch_rate = 0.0f;
      have_target = false;
    }
  } else {
    have_target = false;
  }

  /* YAW 世界角速度内环：以 IMU 世界角速度反馈直接输出 MIT 力矩。 */
  float yaw_torque = 0.0f;
  if (gimbal_active) {
    if (!yaw_active_prev) {
      /* 重新使能时刷新积分历史/DWT 基准，避免长时间停机后的首拍 dt 冲击。 */
      PIDReset(&yaw_rate_pid);
    }
    const float yaw_pid =
        PIDCalculate(&yaw_rate_pid, yaw_rate, imu_yaw_rate);
    if (isfinite(yaw_pid)) {
      yaw_torque = YAW_TORQUE_SIGN * abs_clampf(yaw_pid, YAW_TORQUE_MAX);
    } else {
      PIDReset(&yaw_rate_pid);
    }
  }
  if (!gimbal_active && yaw_active_prev) {
    PIDReset(&yaw_rate_pid);
  }
  yaw_active_prev = gimbal_active;

#if BSP_LOG_ENABLED
  if (gimbal_active &&
      ((uint32_t)(now - yaw_debug_log_tick) >= YAW_DEBUG_LOG_INTERVAL_MS)) {
    yaw_debug_log_tick = now;
    char tgt_str[20];
    char act_str[20];
    char ref_str[20];
    char rate_str[20];
    char tau_str[20];
    (void)Float2StrN(tgt_str, sizeof(tgt_str), yaw_target);
    (void)Float2StrN(act_str, sizeof(act_str), imu_yaw);
    (void)Float2StrN(ref_str, sizeof(ref_str), yaw_rate);
    (void)Float2StrN(rate_str, sizeof(rate_str), imu_yaw_rate);
    (void)Float2StrN(tau_str, sizeof(tau_str), yaw_torque);
    LOG_INFO("YAW调试", "tgt=%s act=%s rref=%s rate=%s tau=%s", tgt_str,
             act_str, ref_str, rate_str, tau_str);
  }
#endif

  /* 小 pitch：正常瞄准用 IMU 角度/角速度双环；折叠/展开与保持用编码器位置+速度环；
   * 两种模式都输出 MIT 力矩，大 pitch 仍使用 POS_VEL 固定位点。 */
  if (!dm_enabled) {
    small_pitch_mode = SMALL_PITCH_HOLD;
    small_pitch_mode_prev = SMALL_PITCH_HOLD;
    small_pitch_hold_valid = false;
    small_pitch_torque = 0.0f;
    PIDReset(&pitch_rate_pid);
    PIDReset(&small_pitch_fold_vel_pid);
  } else if (!small_fb_ok) {
    small_pitch_mode = SMALL_PITCH_HOLD;
    small_pitch_mode_prev = SMALL_PITCH_HOLD;
    small_pitch_hold_valid = false;
    small_pitch_torque = 0.0f;
    PIDReset(&pitch_rate_pid);
    PIDReset(&small_pitch_fold_vel_pid);
  } else {
    small_pitch_mode_e mode = SMALL_PITCH_HOLD;
    if (!armed) {
      mode = SMALL_PITCH_HOLD;
    } else if (fold_state == GIMBAL_FOLD_FOLDING) {
      mode = SMALL_PITCH_FOLD;
    } else if (fold_state == GIMBAL_FOLD_UNFOLD_WAIT) {
      mode = SMALL_PITCH_FOLD;
    } else if (gimbal_active) {
      mode = SMALL_PITCH_AIM;
    } else {
      mode = SMALL_PITCH_HOLD;
    }

    if (mode != small_pitch_mode_prev) {
      PIDReset(&pitch_rate_pid);
      PIDReset(&small_pitch_fold_vel_pid);
      if (mode == SMALL_PITCH_HOLD) {
        small_pitch_hold_pos = fb_small.para.pos;
        small_pitch_hold_valid = true;
      } else {
        small_pitch_hold_valid = false;
      }
    }
    if (mode == SMALL_PITCH_HOLD && !small_pitch_hold_valid) {
      small_pitch_hold_pos = fb_small.para.pos;
      small_pitch_hold_valid = true;
    }

    const float pitch_for_gravity =
        imu_state_ok
            ? imu_pitch
            : (SMALL_PITCH_ENC_TO_IMU_SIGN * fb_small.para.pos +
               SMALL_PITCH_ENC_TO_IMU_OFFSET_RAD);
    float tau = 0.0f;

    if (mode == SMALL_PITCH_AIM) {
      if (imu_state_ok) {
        const float tau_pid =
            PIDCalculate(&pitch_rate_pid, pitch_rate, imu_pitch_rate);
        const float tau_gravity =
            gimbal_calc_pitch_gravity_ff(imu_pitch, true);
        const float tau_ff = PITCH_VEL_FF * pitch_rate;
        const float tau_imu = tau_pid + tau_gravity + tau_ff;
        if (isfinite(tau_imu)) {
          tau = PITCH_TORQUE_SIGN * abs_clampf(tau_imu, PITCH_TORQUE_MAX);
        } else {
          PIDReset(&pitch_rate_pid);
        }
      }
    } else {
      const float target_pos =
          (mode == SMALL_PITCH_FOLD)
              ? ((fold_state == GIMBAL_FOLD_FOLDING) ? SMALL_FOLD_POS_RAD
                                                     : SMALL_UPRIGHT_POS_RAD)
              : small_pitch_hold_pos;
      const float pos_err = target_pos - fb_small.para.pos;
      float vel_ref = SMALL_FOLD_POS_KP * pos_err;
      vel_ref = abs_clampf(vel_ref, SMALL_FOLD_SPEED_RAD_S);
      const float tau_pos =
          PIDCalculate(&small_pitch_fold_vel_pid, vel_ref, fb_small.para.vel);
      const float tau_gravity =
          gimbal_calc_pitch_gravity_ff(pitch_for_gravity, false);
      const float tau_motor = tau_pos + PITCH_TORQUE_SIGN * tau_gravity;
      if (isfinite(tau_motor)) {
        tau = abs_clampf(tau_motor, SMALL_FOLD_TORQUE_MAX);
      } else {
        PIDReset(&small_pitch_fold_vel_pid);
      }
    }

    (void)dm_motor_set_mit_torque(small_pitch, tau);
    small_pitch_torque = tau;
    small_pitch_mode = mode;
    small_pitch_mode_prev = mode;
  }

#if BSP_LOG_ENABLED
  if (small_fb_ok &&
      ((small_pitch_mode != SMALL_PITCH_HOLD) || gimbal_active) &&
      ((uint32_t)(now - pitch_debug_log_tick) >=
       PITCH_DEBUG_LOG_INTERVAL_MS)) {
    pitch_debug_log_tick = now;
    char tgt_str[20];
    char act_str[20];
    char ref_str[20];
    char rate_str[20];
    char tau_str[20];
    char enc_str[20];
    (void)Float2StrN(tgt_str, sizeof(tgt_str), pitch_target);
    (void)Float2StrN(act_str, sizeof(act_str), imu_pitch);
    (void)Float2StrN(ref_str, sizeof(ref_str), pitch_rate);
    (void)Float2StrN(rate_str, sizeof(rate_str), imu_pitch_rate);
    (void)Float2StrN(tau_str, sizeof(tau_str), small_pitch_torque);
    (void)Float2StrN(enc_str, sizeof(enc_str), fb_small.para.pos);
    LOG_INFO("PITCH调试",
             "tgt=%s act=%s rref=%s rate=%s tau=%s enc=%s mode=%u", tgt_str,
             act_str, ref_str, rate_str, tau_str, enc_str,
             (unsigned)small_pitch_mode);
  }
#endif

  taskENTER_CRITICAL();
  gimbal_active_out = gimbal_active;
  yaw_rate_out = gimbal_active ? (yaw_rate * IMU_YAW_SIGN) : 0.0f;
  yaw_torque_out = gimbal_active ? yaw_torque : 0.0f;
  fold_seq_active_out = fold_seq_active;
  taskEXIT_CRITICAL();
}

#else /* BOARD_IS_SLAVE */

#include "board_comm.h"
#include "bsp_log.h"
#include "can_device.h"
#include "dm_motor_ctrl.h"
#include "dm_motor_drv.h"
#include "main.h"

/* YAW 零点预设，单位 rad，坐标系与 dm_motor_feedback_t::total_pos 相同。
 * 当前为预估值，不再从上电位置自动取零点；实车标定时用上位机读取机械正前方
 * 对应的 DM4310 绝对位置，把该读数替换到这里。 */
#define YAW_ZERO_PRESET_RAD (0.0f)

/* 从板本地保持：仅用于失联/失活/停机，不参与正常世界稳定。
 * 正方向与编码器 total_pos 一致；Kp/Kd 按实车标定。 */
#define YAW_HOLD_KP (0.4f)          /* N·m/rad */
#define YAW_HOLD_KD (0.10f)         /* N·m/(rad/s) */
#define YAW_HOLD_TORQUE_MAX (1.5f)  /* N·m */
#define YAW_TORQUE_HARD_LIMIT (3.0f) /* 与主板 YAW_TORQUE_MAX 一致 */
#define YAW_TORQUE_SLEW_NM_PER_S (1500.0f)

static motor_t *yaw_motor;
static bool dm_enabled;
static bool yaw_zero_valid;
static float yaw_zero;
static bool yaw_active_prev;
static bool yaw_hold_valid;
static float yaw_hold_angle;
static float yaw_torque_applied;
static uint32_t yaw_torque_tick;
static bool yaw_online_prev;
static volatile bool yaw_online_out;
static volatile bool yaw_angle_valid;
static volatile float yaw_angle_out;
static volatile bool yaw_vel_valid_out;
static volatile float yaw_vel_out;

void gimbal_control_init(void) {
  yaw_motor = can_device_get_gimbal_yaw();
  dm_enabled = false;
  yaw_zero_valid = true;
  yaw_zero = YAW_ZERO_PRESET_RAD;
  yaw_active_prev = false;
  yaw_hold_valid = false;
  yaw_hold_angle = 0.0f;
  yaw_torque_applied = 0.0f;
  yaw_torque_tick = HAL_GetTick();
  yaw_online_prev = false;
  taskENTER_CRITICAL();
  yaw_online_out = false;
  yaw_angle_valid = false;
  yaw_angle_out = 0.0f;
  yaw_vel_valid_out = false;
  yaw_vel_out = 0.0f;
  taskEXIT_CRITICAL();
}

bool gimbal_control_get_yaw_angle_rad(float *angle_rad) {
  if (angle_rad == NULL) {
    return false;
  }
  taskENTER_CRITICAL();
  const bool valid = yaw_angle_valid;
  const float angle = yaw_angle_out;
  taskEXIT_CRITICAL();
  if (valid) {
    *angle_rad = angle;
  }
  return valid;
}

bool gimbal_control_get_yaw_velocity_rad_s(float *vel) {
  if (vel == NULL) {
    return false;
  }
  taskENTER_CRITICAL();
  const bool valid = yaw_vel_valid_out;
  const float velocity = yaw_vel_out;
  taskEXIT_CRITICAL();
  if (valid) {
    *vel = velocity;
  }
  return valid;
}

bool gimbal_control_is_yaw_online(void) {
  taskENTER_CRITICAL();
  const bool online = yaw_online_out;
  taskEXIT_CRITICAL();
  return online;
}

void Gimbal_Mode(void) {
  if (yaw_motor == NULL) {
    taskENTER_CRITICAL();
    yaw_online_out = false;
    yaw_angle_valid = false;
    yaw_angle_out = 0.0f;
    yaw_vel_valid_out = false;
    yaw_vel_out = 0.0f;
    taskEXIT_CRITICAL();
    return;
  }

  const uint32_t now = HAL_GetTick();

  board_comm_command_t command = {0};
  /* 力矩命令使用更短的新鲜度窗口：主板失联时尽快切本地保持/零力矩。 */
  const bool link = board_comm_get_command_recent(
      now, BOARD_COMM_TORQUE_TIMEOUT_MS, &command);

  dm_motor_feedback_t fb_yaw = {0};
  const bool yaw_fb_ok = dm_motor_get_valid_feedback(
      yaw_motor, &fb_yaw, now, GIMBAL_MOTOR_TIMEOUT_MS);

  if (!dm_enabled) {
    yaw_hold_valid = false;
    yaw_active_prev = false;
    yaw_torque_applied = 0.0f;
    yaw_torque_tick = now;
    if (dm_motor_ensure_enabled(yaw_motor, now, DM_MOTOR_ENABLE_RETRY_MS)) {
      dm_enabled = true;
      LOG_INFO("云台计算", "YAW 已使能（MIT 力矩模式）");
    }
  } else if (!dm_motor_is_enabled(yaw_motor)) {
    dm_enabled = false;
    yaw_hold_valid = false;
    yaw_active_prev = false;
    yaw_torque_applied = 0.0f;
    yaw_torque_tick = now;
    LOG_WARN("云台计算", "YAW 使能丢失，重新清错/使能");
  }

  const bool yaw_online =
      dm_motor_is_online(yaw_motor, now, GIMBAL_MOTOR_TIMEOUT_MS) &&
      yaw_fb_ok && dm_motor_is_enabled(yaw_motor);
  if (yaw_online != yaw_online_prev) {
    if (yaw_online) {
      LOG_INFO("云台计算", "YAW 反馈恢复");
    } else {
      LOG_WARN("云台计算", "YAW 反馈丢失");
    }
    yaw_online_prev = yaw_online;
  }

  const bool yaw_active =
      dm_enabled && link && yaw_online &&
      ((command.flags & BOARD_CMD_GIMBAL) != 0U) &&
      isfinite(command.yaw_torque);

  bool angle_valid = false;
  float angle = 0.0f;
  bool vel_valid = false;
  float joint_vel = 0.0f;

  if (yaw_fb_ok && yaw_zero_valid && isfinite(fb_yaw.total_pos)) {
    const float actual_angle = fb_yaw.total_pos - yaw_zero;

    /* 对外输出单圈最短角度，供底盘跟随和折叠回正使用。 */
    angle = fmodf(actual_angle, M_2PI);
    angle = circle_error(angle, 0.0f, M_2PI);
    angle_valid = isfinite(angle);

    vel_valid = isfinite(fb_yaw.para.vel);
    joint_vel = vel_valid ? fb_yaw.para.vel : 0.0f;

    float tau_cmd = 0.0f;
    if (yaw_active) {
      /* 正常路径：主板 IMU 世界角速度内环已经算好力矩，本板只做保护限幅。 */
      tau_cmd = abs_clampf(command.yaw_torque, YAW_TORQUE_HARD_LIMIT);
      yaw_hold_angle = actual_angle;
      yaw_hold_valid = true;
    } else {
      /* 失联/失活/停机：本地编码器保持关节位置，不参与世界稳定。 */
      if (!yaw_hold_valid || yaw_active_prev) {
        yaw_hold_angle = actual_angle;
        yaw_hold_valid = true;
      }
      tau_cmd = YAW_HOLD_KP * (yaw_hold_angle - actual_angle) -
                YAW_HOLD_KD * joint_vel;
      tau_cmd = abs_clampf(tau_cmd, YAW_HOLD_TORQUE_MAX);
    }

    if (dm_enabled) {
      /* 软力矩变化率：模式切换和收放阶段避免力矩阶跃；正常闭环由主板承担。 */
      uint32_t dt_ms = (uint32_t)(now - yaw_torque_tick);
      if (dt_ms > 20U) {
        dt_ms = 20U;
      }
      const float max_delta =
          YAW_TORQUE_SLEW_NM_PER_S * (float)dt_ms * 0.001f;
      if (tau_cmd > (yaw_torque_applied + max_delta)) {
        tau_cmd = yaw_torque_applied + max_delta;
      } else if (tau_cmd < (yaw_torque_applied - max_delta)) {
        tau_cmd = yaw_torque_applied - max_delta;
      }
      tau_cmd = abs_clampf(tau_cmd, YAW_TORQUE_HARD_LIMIT);
      yaw_torque_applied = tau_cmd;
      yaw_torque_tick = now;
      (void)dm_motor_set_mit_torque(yaw_motor, tau_cmd);
    }
  } else {
    /* 反馈不可用：MIT 模式没有“保持最后位置”的隐含语义，明确给零力矩。 */
    if (dm_enabled) {
      (void)dm_motor_set_mit_torque(yaw_motor, 0.0f);
    }
    yaw_hold_valid = false;
    yaw_torque_applied = 0.0f;
    yaw_torque_tick = now;
    yaw_active_prev = false;
  }

  yaw_active_prev = yaw_active;
  taskENTER_CRITICAL();
  yaw_online_out = yaw_online;
  yaw_angle_valid = angle_valid;
  yaw_angle_out = angle;
  yaw_vel_valid_out = vel_valid;
  yaw_vel_out = joint_vel;
  taskEXIT_CRITICAL();
}

#endif
