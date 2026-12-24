/**
 * @file chassis_control.c
 * @brief 麦克纳姆轮全向底盘控制实现（VT13 遥控器）
 *
 * 注：当前工程的 calculate/CMakeLists.txt 仅编译 DR16 变体，本文件保留与
 * DR16 变体一致的麦克纳姆底盘逻辑，便于后续启用 VT13 时直接使用。
 */
#include "chassis_control.h"
#include "bsp_log.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "can_device.h"
#include "chassis_dynamics.h"
#include "comp_utils.h"
#include "dj_motor_ctrl.h"
#include "pid_location.h"
#include "process.h"
#include "vt13.h"

/* VT13 task owns the decoded command and updates it periodically. */
extern vt13_t *vt13;

/** 底盘电机数量（四轮麦克纳姆）。 */
#define CHASSIS_MOTOR_COUNT (4U)

/* 底盘速度映射参数（M3508 转子 RPM 等效量）。 */
#define CHASSIS_NORMAL_LINEAR_SPEED (3000.0f)
#define CHASSIS_NORMAL_WZ_SPEED (3000.0f)

/** 单轮硬件映射与安装方向（顺序 [FL, FR, RL, RR]）。 */
typedef struct {
  uint8_t can_id; /**< FDCAN2 上的 M3508 设备 ID。 */
  bool reversed;  /**< 驱动方向取反（使“前进为正”）。 */
  const char *name;
} chassis_motor_calib_t;

static const chassis_motor_calib_t
    chassis_motor_calib[CHASSIS_MOTOR_COUNT] = {
        [CHASSIS_MOTOR_FL] = {1U, true, "左前"},
        [CHASSIS_MOTOR_FR] = {2U, false, "右前"},
        [CHASSIS_MOTOR_RL] = {4U, true, "左后"},
        [CHASSIS_MOTOR_RR] = {3U, false, "右后"},
};

/* 底盘电机总线（复用 FDCAN2 共享总线）与实例 */
static dj_motor_bus_t *chassis_bus;
static dj_motor_t chassis_motors[CHASSIS_MOTOR_COUNT];

/* 速度环 PID 实例 */
static PIDInstance pid_speed[CHASSIS_MOTOR_COUNT];

/* 底盘状态与目标速度、前馈缓存 */
static chassis_control_state_t chassis_control_state_;
static float motor_target_speed[CHASSIS_MOTOR_COUNT];
static float torque_ff_current[CHASSIS_MOTOR_COUNT];

/**
 * @brief 初始化底盘 FDCAN2 共享总线与四个 M3508 电机。
 * @return OK 或错误码。
 */
err_t chassis_control_init(void) {
  LOG_DEBUG("底盘计算", "开始初始化 VT13 底盘 FDCAN2 共享总线与四个 M3508 电机");
  chassis_bus = can_device_get_fdcan2_dj_bus();
  if (chassis_bus == NULL) {
    LOG_ERROR("底盘计算", "VT13 FDCAN2 共享 DJI 总线未初始化");
    return STATE_ERR;
  }

  memset(&chassis_control_state_, 0, sizeof(chassis_control_state_));
  memset(motor_target_speed, 0, sizeof(motor_target_speed));
  memset(torque_ff_current, 0, sizeof(torque_ff_current));

  for (uint8_t i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
    const err_t init_result =
        dj_motor_init(&chassis_motors[i], chassis_bus, DJ_MOTOR_M3508,
                      chassis_motor_calib[i].can_id,
                      chassis_motor_calib[i].reversed);
    if (init_result != OK) {
      LOG_ERROR("底盘计算", "VT13 电机初始化失败 wheel=%s motor=%u err=%d",
                chassis_motor_calib[i].name,
                (unsigned)chassis_motor_calib[i].can_id, (int)init_result);
      return init_result;
    }
  }

  LOG_DEBUG("底盘计算", "VT13 底盘 FDCAN2 与四个 M3508 电机初始化完成");
  return OK;
}

static void chassis_speed_pid_init_single(PIDInstance *pid, float kp, float ki,
                                          float kd, float max_out) {
  PIDInit(pid, kp, ki, kd, max_out, 3000.0f, 0.0f,
          PID_Integral_Limit | PID_Derivative_On_Measurement |
              PID_OutputFilter | PID_DerivativeFilter,
          0.0f, 0.0f, 0.0002f, 0.0002f);
}

void chassis_speed_pid_init(void) {
  chassis_speed_pid_init_single(&pid_speed[CHASSIS_MOTOR_FL], 12.0f, 0.0f, 0.0f,
                                12000.0f);
  chassis_speed_pid_init_single(&pid_speed[CHASSIS_MOTOR_FR], 8.0f, 0.0f, 0.0f,
                                12000.0f);
  chassis_speed_pid_init_single(&pid_speed[CHASSIS_MOTOR_RL], 8.0f, 0.0f, 0.0f,
                                12000.0f);
  chassis_speed_pid_init_single(&pid_speed[CHASSIS_MOTOR_RR], 14.0f, 2.0f, 0.0f,
                                12000.0f);
  LOG_DEBUG("底盘计算", "VT13 底盘速度环 PID 初始化完成");
}

static void chassis_motor_pid_control_speed(uint8_t motor_index,
                                            float target_speed) {
  if (motor_index >= CHASSIS_MOTOR_COUNT) {
    return;
  }

  dj_motor_feedback_t feedback;
  if (dj_motor_get_feedback(&chassis_motors[motor_index], &feedback) != OK) {
    return;
  }

  const float current_speed = feedback.speed_rpm;
  float motor_current =
      PIDCalculate(&pid_speed[motor_index], target_speed, current_speed);

  motor_current += torque_ff_current[motor_index];
  motor_current = CONSTRAIN(motor_current, -16384.0f, 16384.0f);

  dj_motor_set_command(&chassis_motors[motor_index], (int16_t)motor_current);
}

static void chassis_stop(void) {
  chassis_control_state_.command.vx = 0.0f;
  chassis_control_state_.command.vy = 0.0f;
  chassis_control_state_.command.wz = 0.0f;
  chassis_control_state_.enabled = 0U;

  if ((chassis_bus == NULL) || !chassis_bus->initialized) {
    return;
  }

  dj_motor_zero_and_flush(chassis_bus, DJ_MOTOR_GROUP_200);
}

static void chassis_control(void) {
  const vt13_cmd_rc_t *command = &vt13->cmd;

  chassis_dynamics_feedforward(torque_ff_current);

  chassis_control_state_.command.vx = -command->ch.l.y * CHASSIS_NORMAL_LINEAR_SPEED;
  chassis_control_state_.command.vy = -command->ch.l.x * CHASSIS_NORMAL_LINEAR_SPEED;
  chassis_control_state_.command.wz = command->ch.r.x * CHASSIS_NORMAL_WZ_SPEED;
  chassis_control_state_.enabled = 1U;

  chassis_dynamics_inverse(chassis_control_state_.command.vx,
                           chassis_control_state_.command.vy,
                           chassis_control_state_.command.wz,
                           motor_target_speed);

  for (uint8_t i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
    chassis_motor_pid_control_speed(i, motor_target_speed[i]);
  }
}

void Chassis_Mode(void) {
  static uint8_t last_mode = 0xFFU;
  uint8_t mode = 0U;

  /* 接收机掉线：底盘必须停止。 */
  if ((vt13 == NULL) || !vt13->online_) {
    if (last_mode != mode) {
      LOG_WARN("底盘计算", "VT13 遥控器离线，底盘停止");
      last_mode = mode;
    }
    chassis_stop();
    return;
  }

  if (vt13->cmd.mode_sw == vt13_CMD_SW_MID) {
    mode = 1U;
    if (last_mode != mode) {
      LOG_INFO("底盘计算", "VT13 进入正常底盘控制模式");
      last_mode = mode;
    }
    chassis_control();
  } else {
    mode = 2U;
    if (last_mode != mode) {
      LOG_WARN("底盘计算", "VT13 档位非中位，底盘停止");
      last_mode = mode;
    }
    chassis_stop();
  }
}
