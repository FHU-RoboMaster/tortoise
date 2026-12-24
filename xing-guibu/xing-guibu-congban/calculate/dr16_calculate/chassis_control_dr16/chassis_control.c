/**
 * @file chassis_control.c
 * @brief 底盘控制实现（DR16 遥控器，双板角色区分）。
 *
 * 主板：根据遥控器生成 (vx, vy, wz)，由 board_comm 下发给从板。
 * 从板：读取主板指令，完成麦克纳姆速度逆解、四路 M3508 速度闭环和跟随。
 */
#include "chassis_control.h"

#include <math.h>
#include <stdbool.h>

#include "FreeRTOS.h"
#include "task.h"

#ifdef BOARD_IS_MAIN
#include "board_comm.h"
#include "bsp_log.h"
#include "dr16.h"
#include "gimbal_control.h"
#include "main.h"

extern DR16_t *dr16;

/* 底盘速度映射与跟随参数（M3508 转子 RPM 量纲）。 */
#define CHASSIS_LINEAR_SPEED (3000.0f)
#define CHASSIS_SPIN_SPEED (3000.0f)

static chassis_control_command_t chassis_command;
static bool chassis_armed;
static bool chassis_follow;
static bool chassis_spin;
static bool link_prev;
static bool rc_online_prev;
static bool rc_finite_prev;
static uint8_t last_left_mode = 0xFFU;

void chassis_control_init(void) {
  taskENTER_CRITICAL();
  chassis_command.vx = 0.0f;
  chassis_command.vy = 0.0f;
  chassis_command.wz = 0.0f;
  chassis_armed = false;
  chassis_follow = false;
  chassis_spin = false;
  taskEXIT_CRITICAL();
  link_prev = false;
  rc_online_prev = false;
  rc_finite_prev = false;
  last_left_mode = 0xFFU;
}

void chassis_speed_pid_init(void) {
  /* 主板只生成速度指令，不在本板运行底盘速度环。 */
}

void Chassis_Mode(void) {
  const uint32_t now = HAL_GetTick();

  board_comm_status_t peer = {0};
  const bool link = board_comm_get_status(now, &peer);
  if (link != link_prev) {
    if (link) {
      LOG_INFO("底盘计算", "CAN3 链路恢复");
    } else {
      LOG_WARN("底盘计算", "CAN3 链路丢失");
    }
    link_prev = link;
  }

  const bool rc_raw = (dr16 != NULL) && dr16->online_;
  const bool rc_finite = DR16_CommandValid(dr16);
  if (rc_raw != rc_online_prev) {
    if (rc_raw) {
      LOG_INFO("底盘计算", "遥控器在线");
    } else {
      LOG_WARN("底盘计算", "遥控器离线");
    }
    rc_online_prev = rc_raw;
    rc_finite_prev = rc_raw;
  }
  if (rc_raw && (rc_finite != rc_finite_prev)) {
    if (rc_finite) {
      LOG_INFO("底盘计算", "遥控器通道恢复有限值");
    } else {
      LOG_ERROR("底盘计算", "遥控器通道存在非有限值");
    }
    rc_finite_prev = rc_finite;
  }
  const bool rc_ok = rc_finite;

  bool left_mid = false;
  bool left_down = false;
  if (rc_ok) {
    uint8_t left_mode = 4U;
    if (dr16->dr16_cmd.sw_l == CMD_SW_UP) {
      left_mode = (uint8_t)CMD_SW_UP;
    } else if (dr16->dr16_cmd.sw_l == CMD_SW_MID) {
      left_mode = (uint8_t)CMD_SW_MID;
    } else if (dr16->dr16_cmd.sw_l == CMD_SW_DOWN) {
      left_mode = (uint8_t)CMD_SW_DOWN;
    }
    if (left_mode != last_left_mode) {
      if (left_mode == (uint8_t)CMD_SW_UP) {
        LOG_INFO("底盘计算", "左开关全停");
      } else if (left_mode == (uint8_t)CMD_SW_MID) {
        LOG_INFO("底盘计算", "进入跟随模式");
      } else if (left_mode == (uint8_t)CMD_SW_DOWN) {
        LOG_INFO("底盘计算", "进入小陀螺模式");
      } else {
        LOG_WARN("底盘计算", "左开关档位非法，底盘停止");
      }
      last_left_mode = left_mode;
    }
    left_mid = dr16->dr16_cmd.sw_l == CMD_SW_MID;
    left_down = dr16->dr16_cmd.sw_l == CMD_SW_DOWN;
  }
  const bool armed = left_mid || left_down;
  /* 折叠/收车时序进行中：停固定自转、强制跟随，用跟随把 YAW 回正再收云台；
   * 回正/过洞期间仍允许按左摇杆平移（边转边平移）。展开直立后自动恢复。 */
  const bool fold_seq = gimbal_control_fold_seq_active();
  const bool follow = fold_seq ? true : left_mid;
  const bool spin = left_down && !fold_seq;

  float vx = 0.0f;
  float vy = 0.0f;
  float wz = 0.0f;
  if (armed && link) {
    vx = -dr16->dr16_cmd.ch.l.y * CHASSIS_LINEAR_SPEED;
    vy = -dr16->dr16_cmd.ch.l.x * CHASSIS_LINEAR_SPEED;
    wz = spin ? CHASSIS_SPIN_SPEED : 0.0f;
  }

  taskENTER_CRITICAL();
  chassis_command.vx = vx;
  chassis_command.vy = vy;
  chassis_command.wz = wz;
  chassis_armed = armed;
  chassis_follow = follow;
  chassis_spin = spin;
  taskEXIT_CRITICAL();
}

void chassis_control_get_command(chassis_control_command_t *command) {
  if (command == NULL) {
    return;
  }
  taskENTER_CRITICAL();
  *command = chassis_command;
  taskEXIT_CRITICAL();
}

bool chassis_control_is_armed(void) {
  taskENTER_CRITICAL();
  const bool armed = chassis_armed;
  taskEXIT_CRITICAL();
  return armed;
}

bool chassis_control_is_follow(void) {
  taskENTER_CRITICAL();
  const bool follow = chassis_follow;
  taskEXIT_CRITICAL();
  return follow;
}

bool chassis_control_is_spin(void) {
  taskENTER_CRITICAL();
  const bool spin = chassis_spin;
  taskEXIT_CRITICAL();
  return spin;
}

#else /* BOARD_IS_SLAVE */

#include "board_comm.h"
#include "bsp_log.h"
#include "can_device.h"
#include "chassis_dynamics.h"
#include "comp_utils.h"
#include "dj_motor_ctrl.h"
#include "gimbal_control.h"
#include "main.h"
#include "pid_device.h"
#include "pid_location.h"

/* 跟随：YAW 零点使用预设值，本地编码器外环 + 本地电机速度阻尼 + 主板 yaw_rate 前馈。 */
#define CHASSIS_MOTOR_TIMEOUT_MS (20U)
#define CHASSIS_FOLLOW_KP (1200.0f)
#define CHASSIS_FOLLOW_KD (30.0f)
#define CHASSIS_FOLLOW_KFF (900.0f)
#define CHASSIS_FOLLOW_SIGN (1.0f)
#define CHASSIS_FOLLOW_MAX (3000.0f)
#define CHASSIS_FOLLOW_DEADBAND (0.01f)
#define CHASSIS_FOLLOW_SOFT (0.05f)

/* 小陀螺：四轮逻辑轮速平均值闭环（WH 同思路），command.wz 作前馈/目标。 */
#define CHASSIS_SPIN_PID_KP (5.0f)
#define CHASSIS_SPIN_PID_KI (0.5f)
#define CHASSIS_SPIN_PID_KD (0.0f)
#define CHASSIS_SPIN_PID_MAX (1500.0f)
#define CHASSIS_SPIN_PID_IMAX (1000.0f)

/* 底盘 wz 统一斜坡，防止进/出档和模式切换突变。 */
#define CHASSIS_WZ_SLEW (150000.0f) /* rpm/s，2 ms 一步约 300 */

static const float chassis_pid_kp[4] = {12.0f, 8.0f, 8.0f, 14.0f};
static const float chassis_pid_ki[4] = {0.0f, 0.0f, 0.0f, 2.0f};
static const float chassis_pid_kd[4] = {0.0f, 0.0f, 0.0f, 0.0f};
#define CHASSIS_PID_MAX_OUTPUT (12000.0f)
#define CHASSIS_PID_INTEGRAL_LIMIT (3000.0f)
#define CHASSIS_PID_OUTPUT_RC (0.0002f)
#define CHASSIS_PID_DERIVATIVE_RC (0.0002f)

static dj_motor_t *chassis[4];
static PIDInstance chassis_pid[4];
static PIDInstance spin_pid;
static pid_device_t chassis_pid_device[4];
static float wz_cmd;
static bool link_prev;
static bool chassis_feedback_ok_prev;
static err_t chassis_stop_err = OK;

void chassis_control_init(void) {
  for (uint8_t i = 0U; i < 4U; ++i) {
    chassis[i] = can_device_get_chassis(i);
  }
  wz_cmd = 0.0f;
  link_prev = false;
  chassis_feedback_ok_prev = true;
  chassis_stop_err = OK;
}

void chassis_speed_pid_init(void) {
  for (uint8_t i = 0U; i < 4U; ++i) {
    PIDInit(&chassis_pid[i], chassis_pid_kp[i], chassis_pid_ki[i],
            chassis_pid_kd[i], CHASSIS_PID_MAX_OUTPUT,
            CHASSIS_PID_INTEGRAL_LIMIT, 0.0f,
            PID_Integral_Limit | PID_Derivative_On_Measurement |
                PID_OutputFilter | PID_DerivativeFilter,
            0.0f, 0.0f, CHASSIS_PID_OUTPUT_RC, CHASSIS_PID_DERIVATIVE_RC);
    const err_t bind = pid_device_init(&chassis_pid_device[i], chassis[i],
                                       PID_DEVICE_POSITIONAL, &chassis_pid[i],
                                       NULL);
    if (bind != OK) {
      LOG_ERROR("底盘计算", "底盘 PID 设备绑定失败 index=%u err=%d",
                (unsigned)i, (int)bind);
    }
  }

  PIDInit(&spin_pid, CHASSIS_SPIN_PID_KP, CHASSIS_SPIN_PID_KI,
          CHASSIS_SPIN_PID_KD, CHASSIS_SPIN_PID_MAX,
          CHASSIS_SPIN_PID_IMAX, 0.0f,
          PID_Integral_Limit | PID_OutputFilter,
          0.0f, 0.0f, 0.002f, 0.0f);
}

/* 跟随项：本地 YAW 编码器外环 + 本地 YAW 电机速度阻尼 + 主板 yaw_rate 前馈。 */
static float chassis_follow_compute(const board_comm_command_t *command) {
  float yaw_angle = 0.0f;
  if (!gimbal_control_get_yaw_angle_rad(&yaw_angle) || !isfinite(yaw_angle)) {
    return 0.0f;
  }

  const float err =
      (fabsf(yaw_angle) < CHASSIS_FOLLOW_DEADBAND) ? 0.0f : yaw_angle;

  float damp = 0.0f;
  float yaw_vel = 0.0f;
  if (gimbal_control_get_yaw_velocity_rad_s(&yaw_vel) && isfinite(yaw_vel)) {
    damp = -CHASSIS_FOLLOW_KD * yaw_vel;
  }

  float out = CHASSIS_FOLLOW_SIGN *
              (CHASSIS_FOLLOW_KP * err +
               CHASSIS_FOLLOW_KFF * command->yaw_rate + damp);
  out = abs_clampf(out, CHASSIS_FOLLOW_MAX);

  /* 小误差三次方软停，避免零点附近来回抖。 */
  if (fabsf(yaw_angle) < CHASSIS_FOLLOW_SOFT) {
    const float k = yaw_angle / CHASSIS_FOLLOW_SOFT;
    out *= k * k * k;
  }
  return out;
}

/* 小陀螺项：四轮逻辑轮速平均值的闭环修正量；command.wz 作前馈。 */
static float chassis_spin_compute(float target_rpm) {
  float sum = 0.0f;
  for (uint8_t i = 0U; i < 4U; ++i) {
    dj_motor_feedback_t feedback = {0};
    if (dj_motor_get_feedback(chassis[i], &feedback) != OK) {
      return 0.0f;
    }
    sum += (float)feedback.speed_rpm;
  }
  return PIDCalculate(&spin_pid, target_rpm, sum * 0.25f);
}

void Chassis_Mode(void) {
  const uint32_t now = HAL_GetTick();

  board_comm_command_t command = {0};
  bool link = board_comm_get_command(now, &command);
  if (link != link_prev) {
    if (link) {
      LOG_INFO("底盘计算", "CAN3 链路恢复");
    } else {
      LOG_WARN("底盘计算", "CAN3 链路丢失");
    }
    link_prev = link;
  }

  if ((chassis[0] == NULL) || (chassis[1] == NULL) ||
      (chassis[2] == NULL) || (chassis[3] == NULL)) {
    return;
  }

  const bool armed = link && ((command.flags & BOARD_CMD_ARMED) != 0U);
  const bool follow = armed && ((command.flags & BOARD_CMD_FOLLOW) != 0U) &&
                      ((command.flags & BOARD_CMD_GIMBAL) != 0U);
  /* 跟随优先，二者互斥，避免标志异常时同时叠加。 */
  const bool spin = armed && !follow && ((command.flags & BOARD_CMD_SPIN) != 0U);

  float follow_wz = 0.0f;
  if (follow) {
    follow_wz = chassis_follow_compute(&command);
  }

  float spin_wz = 0.0f;
  if (spin) {
    spin_wz = chassis_spin_compute(command.wz);
  } else {
    PIDReset(&spin_pid);
  }

  const float wz_target = command.wz + follow_wz + spin_wz;
  const float wz_step = CHASSIS_WZ_SLEW * 0.002f;
  if (wz_target > (wz_cmd + wz_step)) {
    wz_cmd += wz_step;
  } else if (wz_target < (wz_cmd - wz_step)) {
    wz_cmd -= wz_step;
  } else {
    wz_cmd = wz_target;
  }

  float targets[4] = {0.0f};
  chassis_dynamics_inverse(command.vx, command.vy, wz_cmd, targets);

  bool chassis_stop = !armed;
  if (armed) {
    bool all_ok = true;
    for (uint8_t i = 0U; i < 4U; ++i) {
      if (!isfinite(targets[i]) ||
          !dj_motor_is_online(chassis[i], now, CHASSIS_MOTOR_TIMEOUT_MS)) {
        all_ok = false;
      }
    }

    if (all_ok) {
      for (uint8_t i = 0U; i < 4U; ++i) {
        if (pid_device_control_speed(&chassis_pid_device[i], targets[i],
                                     0.0f) != OK) {
          all_ok = false;
        }
      }
    }
    if (!all_ok) {
      chassis_stop = true;
    }

    if (all_ok != chassis_feedback_ok_prev) {
      if (all_ok) {
        LOG_INFO("底盘计算", "底盘反馈与控制恢复");
      } else {
        LOG_WARN("底盘计算", "底盘反馈或控制异常，底盘停止");
      }
      chassis_feedback_ok_prev = all_ok;
    }
  } else {
    chassis_feedback_ok_prev = true;
  }

  if (chassis_stop) {
    wz_cmd = 0.0f;
    PIDReset(&spin_pid);
    for (uint8_t i = 0U; i < 4U; ++i) {
      PIDReset(&chassis_pid[i]);
    }
    const err_t result =
        dj_motor_zero_and_flush(chassis[0]->bus, DJ_MOTOR_GROUP_200);
    if (result != chassis_stop_err) {
      if ((result != OK) && (result != BUSY) && (result != FAILED)) {
        LOG_ERROR("底盘计算", "底盘停机帧发送失败 err=%d", (int)result);
      }
      chassis_stop_err = result;
    }
  }
}

#endif
