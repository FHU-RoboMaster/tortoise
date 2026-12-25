/**
 * @file chassis_control.c
 * @brief 主板底盘速度与模式指令生成实现（DR16 遥控器）。
 */
#include "chassis_control.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "FreeRTOS.h"
#include "board_comm.h"
#include "bsp_log.h"
#include "dr16.h"
#include "gimbal_control.h"
#include "main.h"
#include "task.h"

extern DR16_t *dr16;

/* 底盘速度映射参数（M3508 转子 RPM 量纲）；摇杆正反待装车后按实机方向标定。 */
#define CHASSIS_LINEAR_SPEED (3000.0f)
#define CHASSIS_SPIN_SPEED (3000.0f)

static chassis_control_state_t chassis_state;
static bool link_prev;
static bool rc_online_prev;
static uint8_t last_left_mode = 0xFFU;

void chassis_control_init(void) {
  taskENTER_CRITICAL();
  memset(&chassis_state, 0, sizeof(chassis_state));
  taskEXIT_CRITICAL();
  link_prev = false;
  rc_online_prev = false;
  last_left_mode = 0xFFU;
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

  cmd_rc_t rc = {0};
  const bool rc_ok = DR16_GetSnapshot(dr16, &rc);
  if (rc_ok != rc_online_prev) {
    if (rc_ok) {
      LOG_INFO("底盘计算", "遥控器在线");
    } else {
      LOG_WARN("底盘计算", "遥控器离线或通道非法");
    }
    rc_online_prev = rc_ok;
  }

  bool left_mid = false;
  bool left_down = false;
  if (rc_ok) {
    uint8_t left_mode = 4U;
    if (rc.sw_l == CMD_SW_UP) {
      left_mode = (uint8_t)CMD_SW_UP;
    } else if (rc.sw_l == CMD_SW_MID) {
      left_mode = (uint8_t)CMD_SW_MID;
    } else if (rc.sw_l == CMD_SW_DOWN) {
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
    left_mid = (rc.sw_l == CMD_SW_MID);
    left_down = (rc.sw_l == CMD_SW_DOWN);
  }
  const bool armed = left_mid || left_down;

  /* 折叠/收车时序进行中：停固定自转、强制跟随，用跟随把 YAW 回正再收云台；
   * 回正/过洞期间仍允许按左摇杆平移。展开直立后自动恢复。 */
  const bool fold_seq = gimbal_control_fold_seq_active();
  const bool follow = armed && (fold_seq ? true : left_mid);
  const bool spin = armed && left_down && !fold_seq;

  float vx = 0.0f;
  float vy = 0.0f;
  float wz = 0.0f;
  if (armed && link) {
    vx = -rc.ch.l.y * CHASSIS_LINEAR_SPEED;
    vy = -rc.ch.l.x * CHASSIS_LINEAR_SPEED;
    wz = spin ? CHASSIS_SPIN_SPEED : 0.0f;
  }

  taskENTER_CRITICAL();
  chassis_state.command.vx = vx;
  chassis_state.command.vy = vy;
  chassis_state.command.wz = wz;
  chassis_state.armed = armed;
  chassis_state.follow = follow;
  chassis_state.spin = spin;
  taskEXIT_CRITICAL();
}

void chassis_control_get_state(chassis_control_state_t *state) {
  if (state == NULL) {
    return;
  }
  taskENTER_CRITICAL();
  *state = chassis_state;
  taskEXIT_CRITICAL();
}

void chassis_control_get_command(chassis_control_command_t *command) {
  if (command == NULL) {
    return;
  }
  taskENTER_CRITICAL();
  *command = chassis_state.command;
  taskEXIT_CRITICAL();
}

bool chassis_control_is_armed(void) {
  taskENTER_CRITICAL();
  const bool armed = chassis_state.armed;
  taskEXIT_CRITICAL();
  return armed;
}

bool chassis_control_is_follow(void) {
  taskENTER_CRITICAL();
  const bool follow = chassis_state.follow;
  taskEXIT_CRITICAL();
  return follow;
}

bool chassis_control_is_spin(void) {
  taskENTER_CRITICAL();
  const bool spin = chassis_state.spin;
  taskEXIT_CRITICAL();
  return spin;
}
