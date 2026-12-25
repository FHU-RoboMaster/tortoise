/**
 * @file shoot_control.h
 * @brief 主板发射机构控制接口（两路 M3508 摩擦轮速度闭环与发射模式生成）。
 */
#pragma once

#include "board_config.h"
#include "comp_cmd.h"
#include <stdbool.h>
#include <stdint.h>

#ifndef BOARD_IS_MAIN
#error "This shoot_control.h belongs to the main board (BOARD_IS_MAIN)"
#endif

/** 主板发往 CAN3 的发射一致快照。 */
typedef struct {
  bool friction_ready;
  uint8_t mode;
} shoot_control_comm_state_t;

void shoot_control_init(void);
void shoot_speed_pid_init(void);
void Shoot_Mode(void);

void shoot_control_get_comm_state(shoot_control_comm_state_t *out);
bool shoot_control_friction_ready(void);
uint8_t shoot_control_get_mode(void);
