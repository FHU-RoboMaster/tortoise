/**
 * @file gimbal_control.c
 * @brief 从板云台 YAW 控制实现（DM4310 MIT 力矩执行、本地关节保持与相对角反馈）。
 */
#include "gimbal_control.h"

#include <math.h>
#include <stdbool.h>

#include "FreeRTOS.h"
#include "task.h"

#include "board_comm.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "can_device.h"
#include "comp_utils.h"
#include "dm_motor_ctrl.h"
#include "dm_motor_drv.h"
#include "main.h"

#define GIMBAL_DT_S (0.002f)
#define GIMBAL_MOTOR_TIMEOUT_MS (20U)

/* YAW 零点预设，单位 rad，坐标系与 dm_motor_feedback_t::total_pos 相同。
 * 当前为预估值，实车标定时用上位机读取机械正前方对应的 DM4310 绝对位置后填入。 */
#define YAW_ZERO_PRESET_RAD (0.0f)

/* 从板本地保持：仅用于失联/失活/停机，不参与正常世界稳定。
 * 正方向与编码器 total_pos 一致；Kp/Kd 待装车后标定。 */
#define YAW_HOLD_KP (0.4f)           /* N·m/rad */
#define YAW_HOLD_KD (0.10f)          /* N·m/(rad/s) */
#define YAW_HOLD_TORQUE_MAX (1.5f)   /* N·m */
#define YAW_TORQUE_HARD_LIMIT (3.0f) /* 与主板 YAW_TORQUE_MAX 一致 */
#define YAW_TORQUE_SLEW_NM_PER_S (1500.0f)
#define YAW_TORQUE_DT_MIN_S (0.0002f)
#define YAW_TORQUE_DT_MAX_S (0.02f)

static motor_t *yaw_motor;
static bool dm_enabled;
static bool yaw_zero_valid;
static float yaw_zero;
static bool yaw_active_prev;
static bool yaw_hold_valid;
static float yaw_hold_angle;
static float yaw_torque_applied;
static uint32_t yaw_torque_dwt_cnt;
static bool yaw_torque_dwt_valid;
static bool yaw_online_prev;

static bool yaw_online_out;
static bool yaw_angle_valid;
static float yaw_angle_out;
static bool yaw_vel_valid_out;
static float yaw_vel_out;

void gimbal_control_init(void) {
  yaw_motor = can_device_get_gimbal_yaw();
  dm_enabled = false;
  yaw_zero_valid = true;
  yaw_zero = YAW_ZERO_PRESET_RAD;
  yaw_active_prev = false;
  yaw_hold_valid = false;
  yaw_hold_angle = 0.0f;
  yaw_torque_applied = 0.0f;
  yaw_torque_dwt_cnt = 0U;
  yaw_torque_dwt_valid = false;
  yaw_online_prev = false;

  taskENTER_CRITICAL();
  yaw_online_out = false;
  yaw_angle_valid = false;
  yaw_angle_out = 0.0f;
  yaw_vel_valid_out = false;
  yaw_vel_out = 0.0f;
  taskEXIT_CRITICAL();
}

void gimbal_control_get_comm_status(gimbal_control_comm_status_t *out) {
  if (out == NULL) {
    return;
  }
  taskENTER_CRITICAL();
  out->yaw_online = yaw_online_out;
  out->yaw_angle_valid = yaw_angle_valid;
  out->yaw_angle_rad = yaw_angle_out;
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
  const bool yaw_enabled_now =
      yaw_fb_ok && (fb_yaw.para.state == DM_MOTOR_STATE_ENABLED);

  if (!dm_enabled) {
    yaw_hold_valid = false;
    yaw_active_prev = false;
    yaw_torque_applied = 0.0f;
    yaw_torque_dwt_valid = false;
    if (dm_motor_ensure_enabled(yaw_motor, now, DM_MOTOR_ENABLE_RETRY_MS) &&
        yaw_fb_ok) {
      dm_enabled = true;
      LOG_INFO("云台计算", "YAW 已使能（MIT 力矩模式）");
    }
  } else if (!yaw_enabled_now) {
    dm_enabled = false;
    yaw_hold_valid = false;
    yaw_active_prev = false;
    yaw_torque_applied = 0.0f;
    yaw_torque_dwt_valid = false;
    LOG_WARN("云台计算", "YAW 反馈超时或使能丢失，重新清错/使能");
    (void)dm_motor_ensure_enabled(yaw_motor, now, DM_MOTOR_ENABLE_RETRY_MS);
  }

  const bool yaw_online = dm_enabled && yaw_enabled_now;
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

    /* 对外输出单圈最短角度（±π），供底盘跟随和折叠回正使用。 */
    angle = circle_error(actual_angle, 0.0f, M_2PI);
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
      /* 使用 DWT 精确步长做力矩斜坡，避免 CAN3 唤醒在同 1 ms 内 dt=0 导致力矩冻结。 */
      float dt_s = GIMBAL_DT_S;
      if (!yaw_torque_dwt_valid) {
        (void)DWT_GetDeltaT(&yaw_torque_dwt_cnt);
        yaw_torque_dwt_valid = true;
      } else {
        dt_s = DWT_GetDeltaT(&yaw_torque_dwt_cnt);
        if (!isfinite(dt_s) || (dt_s < YAW_TORQUE_DT_MIN_S)) {
          dt_s = YAW_TORQUE_DT_MIN_S;
        } else if (dt_s > YAW_TORQUE_DT_MAX_S) {
          dt_s = YAW_TORQUE_DT_MAX_S;
        }
      }
      const float max_delta = YAW_TORQUE_SLEW_NM_PER_S * dt_s;
      if (tau_cmd > (yaw_torque_applied + max_delta)) {
        tau_cmd = yaw_torque_applied + max_delta;
      } else if (tau_cmd < (yaw_torque_applied - max_delta)) {
        tau_cmd = yaw_torque_applied - max_delta;
      }
      tau_cmd = abs_clampf(tau_cmd, YAW_TORQUE_HARD_LIMIT);
      yaw_torque_applied = tau_cmd;
      (void)dm_motor_set_mit_torque(yaw_motor, tau_cmd);
    }
  } else {
    /* 反馈不可用：MIT 模式没有“保持最后位置”的隐含语义，明确给零力矩。 */
    if (dm_enabled) {
      (void)dm_motor_set_mit_torque(yaw_motor, 0.0f);
    }
    yaw_hold_valid = false;
    yaw_torque_applied = 0.0f;
    yaw_torque_dwt_valid = false;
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
