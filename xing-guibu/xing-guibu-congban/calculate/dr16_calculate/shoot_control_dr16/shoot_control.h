/**
 * @file shoot_control.h
 * @brief 发射机构控制接口（DR16 遥控器，双板角色区分）。
 */
#pragma once

#include "board_config.h"
#include "comp_cmd.h"
#include <stdbool.h>
#include <stdint.h>

/** 初始化发射机构控制状态；电机已在 can_device 中注册。 */
void shoot_control_init(void);

/** 初始化摩擦轮、拨盘控制所需 PID。 */
void shoot_speed_pid_init(void);

/** 2 ms 周期入口：主板控制摩擦轮并生成发射模式，从板控制拨盘。 */
void Shoot_Mode(void);

#ifdef BOARD_IS_MAIN
bool shoot_control_friction_ready(void);
uint8_t shoot_control_get_mode(void);
#endif

#ifdef BOARD_IS_SLAVE
bool shoot_control_is_dial_online(void);
#endif
