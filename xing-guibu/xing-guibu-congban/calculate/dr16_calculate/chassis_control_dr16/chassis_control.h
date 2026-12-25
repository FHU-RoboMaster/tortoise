/**
 * @file chassis_control.h
 * @brief 从板底盘控制接口（接收 CAN3 速度与模式指令，驱动四路 M3508）。
 */
#pragma once

#include "board_config.h"
#include "comp_cmd.h"
#include <stdbool.h>

#ifndef BOARD_IS_SLAVE
#error "This chassis_control.h belongs to the slave board (BOARD_IS_SLAVE)"
#endif

/** 初始化底盘控制状态；电机已在 can_device 中注册。 */
void chassis_control_init(void);

/** 初始化底盘速度环与小陀螺 PID。 */
void chassis_speed_pid_init(void);

/** 2 ms 周期入口：读取主板指令，完成麦轮逆解、跟随/小陀螺与四路 M3508 速度闭环。 */
void Chassis_Mode(void);
