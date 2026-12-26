/**
 * @file dm_motor_ctrl.h
 * @brief 达妙电机总线注册与反馈查询接口。
 */
#pragma once

#include "bsp_fdcan.h"
#include "dm_motor_def.h"
#include "dm_motor_drv.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef DM_MOTOR_BUS_CAPACITY
#define DM_MOTOR_BUS_CAPACITY (8U)
#endif

/** 使能/清错恢复帧的最小发送间隔（ms），避免故障时每拍刷 CAN。 */
#define DM_MOTOR_ENABLE_RETRY_MS (100U)
/** 使能状态缓存信任窗口（ms）；超期无反馈时不信旧 state==1，重发使能帧唤醒回包。 */
#define DM_MOTOR_FEEDBACK_FRESH_MS (20U)

/** 一条物理 FDCAN 上的达妙电机注册表。 */
typedef struct dm_motor_bus {
  STM32FDCAN_t *fdcan;
  motor_t *motors[DM_MOTOR_BUS_CAPACITY];
  uint8_t count;
  bool initialized;
} dm_motor_bus_t;

/** 初始化总线并订阅一次 RX 回调；须在 FDCAN Start 前调用。 */
err_t dm_motor_bus_init(dm_motor_bus_t *bus, STM32FDCAN_t *fdcan);

/** 注册一个达妙电机实例；须在 FDCAN Start 前调用。 */
err_t dm_motor_init(motor_t *motor, dm_motor_bus_t *bus, uint16_t motor_id,
                    uint16_t mst_id, mode_e mode, bool reversed);

/** 读取反馈快照；`total_pos` 为按 ±PMAX 展开后的连续多圈位置。 */
err_t dm_motor_get_feedback(const motor_t *motor,
                            dm_motor_feedback_t *feedback);

/** 读取反馈，并要求 valid、未超过指定时间窗口且数值均为有限值。
 *  @note 该判定只描述“反馈新鲜且合法”，不包含电机使能/故障状态；
 *        使能前 state 仍为 0，不能把它当作使能判据。 */
bool dm_motor_get_valid_feedback(const motor_t *motor,
                                 dm_motor_feedback_t *feedback,
                                 uint32_t now_tick, uint32_t timeout_ticks);

/** 按位置-速度模式写入目标位置和最大速度；要求电机处于 pos_mode。
 *  @return 发送结果；参数非法或模式不符返回错误码。 */
err_t dm_motor_set_pos_vel(motor_t *motor, float pos, float vel);

/** 按纯速度模式写入目标速度（rad/s）；要求电机处于 spd_mode。
 *  @return 发送结果；参数非法或模式不符返回错误码。 */
err_t dm_motor_set_vel(motor_t *motor, float vel);

/** 按 MIT 模式只下发力矩（pos=0, vel=0, kp=0, kd=0）；要求电机处于 mit_mode。
 *  @return 发送结果；参数非法或模式不符返回错误码。 */
err_t dm_motor_set_mit_torque(motor_t *motor, float torque);

/** 判断电机是否在指定超时窗口内收到过反馈。 */
bool dm_motor_is_online(const motor_t *motor, uint32_t now_tick,
                        uint32_t timeout_ticks);

/** 读取反馈中的电机状态，判断是否处于使能态（state == 1）。 */
bool dm_motor_is_enabled(const motor_t *motor);

/** 确保电机处于使能态：仅当反馈新鲜（<= DM_MOTOR_FEEDBACK_FRESH_MS）且
 *  state==1 才返回 true；反馈新鲜且处于故障态时发送清错，其余情况（含失联后
 *  缓存过期）限速发送使能帧唤醒回包；同一电机两次恢复帧至少间隔 retry_ms。
 *  @return 当前是否已确认新鲜使能（发帧后需等反馈确认，本拍返回 false）。 */
bool dm_motor_ensure_enabled(motor_t *motor, uint32_t now_tick,
                             uint32_t retry_ms);

/** 读取控制/特殊帧累计发送成功与失败次数。 */
err_t dm_motor_get_tx_stats(const motor_t *motor, uint32_t *ok_count,
                            uint32_t *fail_count);

#ifdef __cplusplus
}
#endif
