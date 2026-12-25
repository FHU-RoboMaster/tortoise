/**
 * @file dm_motor_def.h
 * @brief 达妙电机协议与对象定义。
 */
#pragma once

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/** DM4310 出厂映射范围（反馈解码与 MIT 模式共用）。 */
#define DM4310_MIT_PMAX (12.5f)
#define DM4310_MIT_VMAX (30.0f)
#define DM4310_MIT_TMAX (10.0f)

/** 反馈 byte0 高 4 bit 的电机状态码（DM4310 协议）。 */
#define DM_MOTOR_STATE_DISABLED (0)
#define DM_MOTOR_STATE_ENABLED (1)
#define DM_MOTOR_STATE_FAULT_MIN (8) /**< 8 及以上为过压/欠压/过流/过温/通信丢失等故障 */

/** 驱动器寄存器参数及参数轮询状态。 */
typedef struct {
  uint8_t read_flag;
  uint8_t write_flag;
  uint8_t save_flag;

  float UV_Value;
  float KT_Value;
  float OT_Value;
  float OC_Value;
  float ACC;
  float DEC;
  float MAX_SPD;
  uint32_t MST_ID;
  uint32_t ESC_ID;
  uint32_t TIMEOUT;
  uint32_t cmode;
  float Damp;
  float Inertia;
  uint32_t hw_ver;
  uint32_t sw_ver;
  uint32_t SN;
  uint32_t NPP;
  float Rs;
  float Ls;
  float Flux;
  float Gr;
  float PMAX;
  float VMAX;
  float TMAX;
  float I_BW;
  float KP_ASR;
  float KI_ASR;
  float KP_APR;
  float KI_APR;
  float OV_Value;
  float GREF;
  float Deta;
  float V_BW;
  float IQ_cl;
  float VL_cl;
  uint32_t can_br;
  uint32_t sub_ver;
  float u_off;
  float v_off;
  float k1;
  float k2;
  float m_off;
  float dir;
  float p_m;
  float x_out;
} esc_inf_t;

/** 实时反馈解析结果。 */
typedef struct {
  int id;
  int state;
  int p_int;
  int v_int;
  int t_int;
  int kp_int;
  int kd_int;
  float pos;
  float vel;
  float tor;
  float Kp;
  float Kd;
  float Tmos;
  float Tcoil;
} motor_fbpara_t;

/** 上层写入的控制目标。 */
typedef struct {
  uint8_t mode;
  float pos_set;
  float vel_set;
  float tor_set;
  float cur_set;
  float kp_set;
  float kd_set;
} motor_ctrl_t;

/** 任务侧一致的反馈快照。 */
typedef struct {
  motor_fbpara_t para;
  uint32_t last_feedback_tick;
  bool valid;
  int32_t position_wrap_count; /**< 逻辑方向下跨过 ±PMAX 边界的周期数，每个周期为 2*PMAX */
  float total_pos;             /**< 逻辑方向下展开后的连续多圈位置，单位 rad */
} dm_motor_feedback_t;

typedef struct dm_motor_bus dm_motor_bus_t;

/** 单个达妙电机对象。 */
typedef struct motor {
  uint16_t id;        /**< 控制帧基础 CAN ID */
  uint16_t mst_id;    /**< 反馈帧 CAN ID */
  dm_motor_bus_t *bus;
  bool reversed;
  bool initialized;
  bool feedback_valid;
  uint32_t last_feedback_tick;
  motor_fbpara_t para;
  motor_ctrl_t ctrl;
  esc_inf_t tmp;
  bool position_initialized;   /**< 是否已用首帧反馈建立位置回绕计数 */
  uint16_t last_p_int;         /**< 上一帧原始 16 bit 位置量化值 */
  int32_t position_wrap_count; /**< 原始方向下跨过 ±PMAX 边界的周期数 */
  uint32_t last_recover_tick;  /**< 上次发送清错/使能恢复帧的 HAL tick */
  bool recover_attempted;      /**< 是否已发送过首次恢复帧（避免上电前 100ms 干等） */
  uint32_t tx_ok_count;        /**< 控制/特殊帧发送成功次数 */
  uint32_t tx_fail_count;      /**< 控制/特殊帧发送失败次数 */
} motor_t;
