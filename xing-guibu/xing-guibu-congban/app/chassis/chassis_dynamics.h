/**
 * @file chassis_dynamics.h
 * @brief 底盘动力学模块接口 - 麦克纳姆轮全向底盘运动学逆解与坡面重力前馈补偿
 *
 * 本模块与具体电机驱动、遥控协议解耦，仅提供纯数学解算：
 *   - chassis_dynamics_inverse：底盘三自由度速度 (vx, vy, wz) -> 四轮目标速度；
 *   - chassis_dynamics_feedforward：按 IMU 姿态角计算四轮重力前馈电流。
 */
#pragma once

/** 底盘轮组数量（四轮麦克纳姆） */
#define CHASSIS_DYNAMICS_WHEEL_COUNT (4U)

/**
 * @brief 设置底盘姿态角，供重力前馈补偿使用。
 *
 * @param yaw         偏航角 (rad)，本模块未使用，保留接口。
 * @param pitch       俯仰角 (rad)，底盘前后倾斜角度。
 * @param roll        横滚角 (rad)，底盘左右倾斜角度。
 * @param motor_yaw   偏航角速度 (rad/s)，本模块未使用，保留接口。
 * @param motor_pitch 机械俯仰角偏移 (rad)，底盘机械结构的固有俯仰角偏置。
 *
 * @note 由姿态估计模块（如 IMU 任务）周期调用；未调用时 pitch_/roll_/mp_ 恒为 0，
 *       前馈输出严格为 0。
 */
void chassis_dynamics_set_attitude(float yaw, float pitch, float roll,
                                   float motor_yaw, float motor_pitch);

/**
 * @brief 麦克纳姆轮运动学逆解，将底盘速度指令转换为四轮目标速度。
 *
 * 坐标系约定：+X 前、+Y 左、+Z 上、+wz 俯视逆时针（与 chassis_control.h 一致）。
 * 输出顺序固定为 [FL, FR, RL, RR]：
 *   o[0] 左前轮 FL；o[1] 右前轮 FR；o[2] 左后轮 RL；o[3] 右后轮 RR。
 *
 * @param vx  底盘前进速度 (+X)。
 * @param vy  底盘左移速度 (+Y)。
 * @param wz  底盘绕 Z 轴角速度 (+wz 俯视逆时针)。
 * @param out 输出四轮目标速度，顺序 [FL, FR, RL, RR]。
 *
 * @note 输出为“运动学正方向”，不等同于电机机械正转方向；电机正反转由控制层的
 *       reversed 参数统一处理。左右麦轮镜像安装，本逆解必须与
 *       reversed=[true,false,true,false]（FL/FR/RL/RR，即左前、左后取反）配套；
 *       若四轮都不取反，vx 前进会退化为原地自转。
 */
void chassis_dynamics_inverse(float vx, float vy, float wz,
                              float out[CHASSIS_DYNAMICS_WHEEL_COUNT]);

/**
 * @brief 基于姿态的坡面重力前馈补偿。
 *
 * 实际俯仰角 = 测量俯仰角 - 机械偏移角；按横滚/俯仰的 sin 分量计算重力落在
 * 各轮上的力矩（系数 √2·R·K），倾斜越明显补偿越大。
 *
 * @param out_current 输出四轮前馈电流，顺序 [FL, FR, RL, RR]，应叠加到速度环 PID
 *                    输出上以提高坡面响应。
 */
void chassis_dynamics_feedforward(
    float out_current[CHASSIS_DYNAMICS_WHEEL_COUNT]);
