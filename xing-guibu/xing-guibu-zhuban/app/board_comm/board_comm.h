/**
 * @file board_comm.h
 * @brief CAN3 双板通信协议与命令/状态载荷定义。
 */
#pragma once

#include "bsp_fdcan.h"
#include "comp_cmd.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <stdint.h>

#define BOARD_COMM_ID_MAIN_TO_SLAVE (0x300U)
#define BOARD_COMM_ID_SLAVE_TO_MAIN (0x301U)
#define BOARD_COMM_PERIOD_MS (1U)
#define BOARD_COMM_TIMEOUT_MS (20U)
#define BOARD_COMM_TORQUE_TIMEOUT_MS (8U)
#define BOARD_COMM_PAYLOAD_SIZE (52U)
#define BOARD_COMM_FRAME_SIZE (64U)
#define BOARD_COMM_RX_NOTIFY (1U << 0U)

/* 主板下发给从板的命令标志。 */
#define BOARD_CMD_ARMED (0x01U)
#define BOARD_CMD_GIMBAL (0x02U)
#define BOARD_CMD_FRICTION_READY (0x04U)
#define BOARD_CMD_FOLLOW (0x08U)
#define BOARD_CMD_SPIN (0x10U)
#define BOARD_CMD_FOLD_ALIGN (0x20U) /* 折叠前回正阶段：允许仅靠本地 YAW 编码器跟随 */

/* 从板回传给主板的状态标志。 */
#define BOARD_STATUS_YAW_ONLINE (0x01U)
#define BOARD_STATUS_DIAL_ONLINE (0x02U)
#define BOARD_STATUS_YAW_ANGLE_VALID (0x04U) /* YAW 相对角度是否有效 */

typedef enum {
  BOARD_COMM_ROLE_MAIN = 0U,
  BOARD_COMM_ROLE_SLAVE = 1U,
} board_comm_role_e;

/** 主板 -> 从板：底盘速度、YAW 力矩、YAW 角速度前馈、模式标志和发射模式。 */
typedef struct __attribute__((packed)) {
  float vx;
  float vy;
  float wz;
  float yaw_rate;    /* 期望世界 YAW 角速度，供底盘跟随前馈 */
  float yaw_torque;  /* YAW 世界角速度内环输出力矩，N·m */
  uint8_t flags;
  uint8_t shoot_mode; /* 0 停止，1 单发，2 连发 */
} board_comm_command_t;

/** 从板 -> 主板：YAW、拨盘等机构在线状态，以及 YAW 相对角度（供折叠前回正判定）。 */
typedef struct __attribute__((packed)) {
  uint8_t flags;
  float yaw_angle; /* 从板 YAW 相对预设零点角度，单位 rad，±PI 归一化 */
  float bullet_speed; /* 从板裁判系统 0x0207 实时弹速，m/s；无效时为 0 */
} board_comm_status_t;

/** 固定 64 字节帧：12 字节头 + 52 字节预留负载。 */
typedef struct __attribute__((packed)) {
  uint8_t magic;
  uint8_t version;
  uint8_t src_role;
  uint8_t flags;
  uint16_t seq;
  uint16_t payload_len;
  uint32_t uptime_ms;
  uint8_t payload[BOARD_COMM_PAYLOAD_SIZE];
} board_comm_frame_t;

#ifdef __cplusplus
extern "C" {
#endif

err_t board_comm_init(STM32FDCAN_t *fdcan, board_comm_role_e role);

/** 主板周期发送命令；槽位不对或发送失败时返回错误码。 */
err_t board_comm_send_command(uint32_t now_ms,
                              const board_comm_command_t *command);

/** 从板周期发送状态；槽位不对或发送失败时返回错误码。 */
err_t board_comm_send_status(uint32_t now_ms,
                             const board_comm_status_t *status);

/** 从板读取主板命令；链路超时或载荷非法时返回 false。 */
bool board_comm_get_command(uint32_t now_ms, board_comm_command_t *out);

/** 从板读取主板命令，并允许指定更短的命令新鲜度窗口（用于 YAW 力矩看门狗）。 */
bool board_comm_get_command_recent(uint32_t now_ms, uint32_t max_age_ms,
                                   board_comm_command_t *out);

/** 设置接收 0x300/0x301 后需要通知的任务；用于从板即时施加 YAW 力矩。 */
void board_comm_set_notify_task(TaskHandle_t task);

/** 主板读取从板状态；链路超时或载荷长度不匹配时返回 false。 */
bool board_comm_get_status(uint32_t now_ms, board_comm_status_t *out);

bool board_comm_peer_online(uint32_t now_ms);

#ifdef __cplusplus
}
#endif
