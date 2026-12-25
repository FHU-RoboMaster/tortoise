/**
 * @file shoot_control.h
 * @brief 从板拨盘发射控制接口（DM4310 POS_VEL 单发/连发与卡弹反拨）。
 */
#pragma once

#include "board_config.h"
#include "comp_cmd.h"
#include <stdbool.h>
#include <stdint.h>

#ifndef BOARD_IS_SLAVE
#error "This shoot_control.h belongs to the slave board (BOARD_IS_SLAVE)"
#endif

/** 初始化拨盘控制状态；电机已在 can_device 中注册。 */
void shoot_control_init(void);

/** 2 ms 周期入口：按主板发射模式执行拨盘单发、连发及卡弹保护。 */
void Shoot_Mode(void);

bool shoot_control_is_dial_online(void);
