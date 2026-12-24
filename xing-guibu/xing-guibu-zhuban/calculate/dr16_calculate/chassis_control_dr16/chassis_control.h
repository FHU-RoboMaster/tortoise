/**
 * @file chassis_control.h
 * @brief 底盘控制接口（DR16 遥控器，双板角色区分）。
 */
#pragma once

#include "board_config.h"
#include "comp_cmd.h"
#include <stdbool.h>

/** 底盘机体坐标系速度指令（M3508 转子 RPM 量纲）。 */
typedef struct {
  float vx; /**< +X 前进 */
  float vy; /**< +Y 左移 */
  float wz; /**< +wz 逆时针 */
} chassis_control_command_t;

/** 初始化底盘控制状态；电机已在 can_device 中注册。 */
void chassis_control_init(void);

/** 初始化底盘速度环 PID。 */
void chassis_speed_pid_init(void);

/** 2 ms 周期入口：主板生成速度指令，从板驱动四路 M3508。 */
void Chassis_Mode(void);

#ifdef BOARD_IS_MAIN
/** 主板读取最近一次生成的底盘速度指令。 */
void chassis_control_get_command(chassis_control_command_t *command);
bool chassis_control_is_armed(void);
bool chassis_control_is_follow(void);
bool chassis_control_is_spin(void);
#endif
