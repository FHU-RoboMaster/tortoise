/**
 * @file chassis_dynamics.c
 * @brief 底盘动力学模块 - 麦克纳姆轮全向底盘运动学逆解与坡面重力前馈补偿
 * @details 将底盘目标速度转换为各轮目标速度，并根据姿态角计算重力前馈补偿。
 */

#include "chassis_dynamics.h"

#include <math.h>

/* ==================== 物理参数定义 ==================== */
#define G 20.0f    // 车重等效系数，用于计算重力补偿力矩
#define R 0.076f   // 麦克纳姆轮有效半径 (m)
#define K 1000.0f  // 力到电机输出的转换系数

/* ==================== 静态变量 - 姿态信息 ==================== */
static float pitch_; // 当前俯仰角 (rad)，底盘相对水平面的前后倾斜角度
static float roll_;  // 当前横滚角 (rad)，底盘相对水平面的左右倾斜角度
static float mp_;    // 机械俯仰角偏移 (rad)，底盘机械结构的固有俯仰角偏置

/**
 * @brief 设置底盘姿态角度，供后续重力补偿计算使用。
 * @param y  偏航角 (rad)，未使用。
 * @param p  俯仰角 (rad)。
 * @param r  横滚角 (rad)。
 * @param my 偏航角速度 (rad/s)，未使用。
 * @param mp 机械俯仰角偏移 (rad)。
 */
void chassis_dynamics_set_attitude(float y, float p, float r, float my,
                                   float mp) {
  (void)y;     // 偏航角在本模块中未使用
  (void)my;    // 偏航角速度在本模块中未使用
  pitch_ = p;  // 保存俯仰角
  roll_ = r;   // 保存横滚角
  mp_ = mp;    // 保存机械俯仰角偏移
}

/**
 * @brief 麦克纳姆轮运动学逆解。
 *
 * 麦克纳姆轮布局（俯视图）：
 *        前 (+X)
 *          ↑
 *   FL / FR   （45° 麦轮）
 *   RL \ RR
 *         后
 *
 * 系数 s = √2/2；四轮速度为 vx、vy、wz 的线性组合。
 * 输出顺序固定为 [FL, FR, RL, RR]。
 *
 * 注意：本式已按“左轮取反”形式写出，须与电机 reversed=[T,F,T,F] 配套使用，
 *       否则 vx 前进会退化为原地自转（详见 chassis_dynamics.md）。
 *
 * @param vx 底盘 +X 方向线速度（前进为正）。
 * @param vy 底盘 +Y 方向线速度（左移为正）。
 * @param wz 底盘绕 Z 轴角速度（俯视逆时针为正）。
 * @param o  输出四轮目标速度，顺序 [FL, FR, RL, RR]。
 */
void chassis_dynamics_inverse(float vx, float vy, float wz, float o[4]) {
  const float s = 0.70710678118f; // √2/2 = sin(45°) = cos(45°)

  /* 输出顺序 [FL, FR, RL, RR]：
   *   FL = -s·vx - s·vy + wz
   *   FR =  s·vx - s·vy + wz
   *   RL = -s·vx + s·vy + wz
   *   RR =  s·vx + s·vy + wz
   */
  o[0] = -s * vx - s * vy + wz; // FL：左前
  o[1] = s * vx - s * vy + wz;  // FR：右前
  o[2] = -s * vx + s * vy + wz; // RL：左后
  o[3] = s * vx + s * vy + wz;  // RR：右后
}

/**
 * @brief 基于姿态的坡面重力前馈补偿。
 *
 * 补偿原理：底盘倾斜时，重力会在倾斜方向产生额外力矩。用 sin(角度) 计算重力
 * 在各轮上的分量，提前补偿以维持稳定控制。
 *
 * 力矩计算公式：q = √2·R·K，每个轮子的补偿量取决于横滚角和俯仰角的组合影响。
 *
 * @param o 输出四轮前馈电流，顺序 [FL, FR, RL, RR]。
 */
void chassis_dynamics_feedforward(float o[4]) {
  const float p = pitch_ - mp_;      // 实际俯仰角 = 测量俯仰角 - 机械偏移角
  const float r = roll_;             // 横滚角
  const float q = 1.41421356237f * R * K; // √2·R·K，归一化系数

  o[0] = (-G * sinf(r) - G * sinf(p)) * q; // 左前轮
  o[1] = (G * sinf(r) - G * sinf(p)) * q;  // 右前轮
  o[2] = (-G * sinf(r) + G * sinf(p)) * q; // 左后轮
  o[3] = (G * sinf(r) + G * sinf(p)) * q;  // 右后轮
}
