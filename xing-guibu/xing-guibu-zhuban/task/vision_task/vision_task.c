/**
 * @file vision_task.c
 * @brief 主板视觉 USB CDC 通信任务（500Hz 上报云台姿态与实时弹速，实时下发自瞄目标）。
 */
#include "vision_task.h"

#include <math.h>
#include <stdbool.h>

#include "FreeRTOS.h"
#include "board_comm.h"
#include "board_config.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "gimbal_control.h"
#include "imu_485_task.h"
#include "task.h"
#include "usb_device.h"

#ifndef BOARD_IS_MAIN
#error "This vision_task.c belongs to the main board (BOARD_IS_MAIN)"
#endif

// ==================== 视觉任务运行参数 ====================

#define VISION_TX_PERIOD_MS (2u)       //! 电控 -> 视觉姿态帧发送周期（ms，500Hz）
#define VISION_LOG_PERIOD_MS (1000u)   //! RTT 状态摘要与限流打印周期（ms）
#define VISION_STATUS_LOG_ENABLED (0u) //! 1=周期打印视觉TX/RX状态到RTT，0=静默
#define VISION_IMU_TIMEOUT_MS (200u)   //! RS485 IMU 姿态有效超时时间（ms）
#define VISION_DEG_TO_RAD (0.0174532925f)
#define VISION_RAD_TO_DEG (57.2957795f)

/* 视觉上报姿态与角速度符号（与 gimbal_control 保持一致，待装车后实测标定）。 */
#define VISION_IMU_YAW_SIGN (1.0f)
#define VISION_IMU_PITCH_SIGN (1.0f)

extern USBD_HandleTypeDef hUsbDeviceHS;

//! 便于 EmberProbe 实时观测视觉 USB 链路与收发角度的调试结构体。
typedef struct {
  uint8_t usb_configured;
  uint8_t host_ready;
  uint8_t vision_online;
  uint8_t rx_mode;
  float tx_yaw_deg;
  float tx_pitch_deg;
  float tx_bullet_speed;
  float rx_yaw_deg;
  float rx_pitch_deg;
  float rx_yaw_vel_dps;
  float rx_pitch_vel_dps;
  uint32_t rx_ok_count;
  uint32_t rx_crc_err_count;
  uint32_t tx_ok_count;
  uint32_t tx_busy_count;
  uint32_t tx_err_count;
  uint32_t tx_timestamp_us;
} vision_debug_t;

//! 全局视觉通信对象指针，供发射模块只读读取最新视觉指令快照。
Vision_t *vision = NULL;
__attribute__((used)) vision_debug_t g_vision_debug;

//! 将最新视觉目标推送到云台的目标接口；按 rx_ok_count 去重并在 NO_CTRL/离线时立即清目标。
static void VisionTask_ApplyTargetToGimbal(void)
{
  static uint32_t last_rx_ok_count = 0U;
  static bool have_rx_ok_count = false;
  static bool target_active = false;

  if (vision == NULL) {
    if (target_active) {
      control_clear_vision_target();
      target_active = false;
    }
    return;
  }

  vision_snapshot_t snap;
  if (!Vision_GetSnapshot(vision, &snap)) {
    if (target_active) {
      control_clear_vision_target();
      target_active = false;
    }
    return;
  }

  if (have_rx_ok_count && (snap.stats.rx_ok_count == last_rx_ok_count)) {
    return;
  }
  have_rx_ok_count = true;
  last_rx_ok_count = snap.stats.rx_ok_count;

  if ((snap.data.mode != (uint8_t)VISION_RX_MODE_CTRL_NO_FIRE) &&
      (snap.data.mode != (uint8_t)VISION_RX_MODE_CTRL_FIRE)) {
    /* 视觉退出控制时立即清掉旧目标与前馈角速度，避免云台继续甩头 100 ms。 */
    control_clear_vision_target();
    target_active = false;
    return;
  }

  control_set_vision_target_ex(snap.data.yaw, snap.data.pitch,
                               snap.data.yaw_vel, snap.data.pitch_vel);
  target_active = true;
}

// ==================== 任务内部辅助函数 ====================

//! 从 RS485 IMU（DM-IMU-L1）读取实时姿态快照，填充 47 字节 GimbalToVision 发送载荷。
static void VisionTask_FillTxFromImu485(vision_tx_data_t *tx_out,
                                        const char **q_source_out)
{
  *tx_out = (vision_tx_data_t){
      .mode = (uint8_t)VISION_TX_MODE_AUTO_AIM,
      .q = {1.0f, 0.0f, 0.0f, 0.0f},
      .yaw = 0.0f,
      .yaw_vel = 0.0f,
      .pitch = 0.0f,
      .pitch_vel = 0.0f,
      .bullet_speed = 0.0f,
      .bullet_count = 0u,
      .timestamp_us = (uint32_t)DWT_GetTimeline_us(),
  };
  *q_source_out = "DEFAULT";

  if ((imu_485_device == NULL) || (imu_485_device->init_error_ != OK)) {
    return;
  }

  dm_imu_t_t imu_snapshot;
  imu485_meta_t imu_meta;
  const bool imu_online =
      imu_485_get_snapshot(imu_485_device, &imu_snapshot, &imu_meta);
  /* 在临界区外采样 64 位 DWT 微秒时间戳，缩短关中断窗口。 */
  tx_out->timestamp_us = (uint32_t)DWT_GetTimeline_us();

  if (!imu_online) {
    return;
  }

  const uint32_t now_ms = HAL_GetTick();
  const bool euler_fresh =
      ((imu_meta.valid & IMU485_VALID_EULER) != 0u) &&
      time_within_ms(now_ms, imu_meta.t_euler_ms, VISION_IMU_TIMEOUT_MS) &&
      isfinite(imu_snapshot.roll) && isfinite(imu_snapshot.pitch) &&
      isfinite(imu_snapshot.yaw);

  const bool quat_ready =
      ((imu_meta.valid & IMU485_VALID_QUAT) != 0u) &&
      time_within_ms(now_ms, imu_meta.t_quat_ms, VISION_IMU_TIMEOUT_MS);
  const bool quat_finite =
      quat_ready && isfinite(imu_snapshot.quaternion[0]) &&
      isfinite(imu_snapshot.quaternion[1]) &&
      isfinite(imu_snapshot.quaternion[2]) &&
      isfinite(imu_snapshot.quaternion[3]);
  const float quat_norm_sq =
      quat_finite
          ? ((imu_snapshot.quaternion[0] * imu_snapshot.quaternion[0]) +
             (imu_snapshot.quaternion[1] * imu_snapshot.quaternion[1]) +
             (imu_snapshot.quaternion[2] * imu_snapshot.quaternion[2]) +
             (imu_snapshot.quaternion[3] * imu_snapshot.quaternion[3]))
          : 0.0f;
  const bool quat_valid =
      quat_finite && (quat_norm_sq >= 0.25f) && (quat_norm_sq <= 4.0f);

  if (quat_valid) {
    const float inv_norm = 1.0f / sqrtf(quat_norm_sq);
    tx_out->q[0] = imu_snapshot.quaternion[0] * inv_norm;
    tx_out->q[1] = imu_snapshot.quaternion[1] * inv_norm;
    tx_out->q[2] = imu_snapshot.quaternion[2] * inv_norm;
    tx_out->q[3] = imu_snapshot.quaternion[3] * inv_norm;
    *q_source_out = "QUAT";
  } else if (euler_fresh) {
    Vision_EulerRadToQuat(
        imu_snapshot.roll * VISION_DEG_TO_RAD,
        imu_snapshot.pitch * VISION_DEG_TO_RAD * VISION_IMU_PITCH_SIGN,
        imu_snapshot.yaw * VISION_DEG_TO_RAD * VISION_IMU_YAW_SIGN, tx_out->q);
    *q_source_out = "EULER";
  }

  if (euler_fresh) {
    tx_out->yaw = imu_snapshot.yaw * VISION_DEG_TO_RAD * VISION_IMU_YAW_SIGN;
    tx_out->pitch =
        imu_snapshot.pitch * VISION_DEG_TO_RAD * VISION_IMU_PITCH_SIGN;
  } else if (quat_valid) {
    float q_yaw = 0.0f;
    float q_pitch = 0.0f;
    Vision_QuatToYawPitchRad(tx_out->q, &q_yaw, &q_pitch);
    tx_out->yaw = q_yaw * VISION_IMU_YAW_SIGN;
    tx_out->pitch = q_pitch * VISION_IMU_PITCH_SIGN;
  }

  const bool gyro_fresh =
      ((imu_meta.valid & IMU485_VALID_GYRO) != 0u) &&
      time_within_ms(now_ms, imu_meta.t_gyro_ms, VISION_IMU_TIMEOUT_MS) &&
      isfinite(imu_snapshot.gyro[1]) && isfinite(imu_snapshot.gyro[2]);
  if (gyro_fresh) {
    if (euler_fresh) {
      /* 与 gimbal_control 统一：将体轴角速度投影到世界系欧拉角速度。 */
      const float roll_rad = imu_snapshot.roll * VISION_DEG_TO_RAD;
      const float pitch_rad = imu_snapshot.pitch * VISION_DEG_TO_RAD;
      float cos_pitch = cosf(pitch_rad);
      if (fabsf(cos_pitch) < 0.2f) {
        cos_pitch = (cos_pitch >= 0.0f) ? 0.2f : -0.2f;
      }
      const float yaw_rate_world =
          (imu_snapshot.gyro[1] * sinf(roll_rad) +
           imu_snapshot.gyro[2] * cosf(roll_rad)) /
          cos_pitch;
      const float pitch_rate_world =
          imu_snapshot.gyro[1] * cosf(roll_rad) -
          imu_snapshot.gyro[2] * sinf(roll_rad);
      if (isfinite(yaw_rate_world)) {
        tx_out->yaw_vel = yaw_rate_world * VISION_IMU_YAW_SIGN;
      }
      if (isfinite(pitch_rate_world)) {
        tx_out->pitch_vel = pitch_rate_world * VISION_IMU_PITCH_SIGN;
      }
    } else {
      tx_out->yaw_vel = imu_snapshot.gyro[2] * VISION_IMU_YAW_SIGN;
      tx_out->pitch_vel = imu_snapshot.gyro[1] * VISION_IMU_PITCH_SIGN;
    }
  }

  /* 裁判系统 0x0207 实时弹速在从板采集，经 CAN3 状态帧转发到主板；无有效值保持 0。 */
  board_comm_status_t peer = {0};
  if (board_comm_get_status(now_ms, &peer)) {
    const float ref_bullet_speed = peer.bullet_speed;
    if (isfinite(ref_bullet_speed) && (ref_bullet_speed > 5.0f) &&
        (ref_bullet_speed < 40.0f)) {
      tx_out->bullet_speed = ref_bullet_speed;
    }
  }
}

//! 刷新 EmberProbe 实时观测结构体（每次发送周期更新）。
static void VisionTask_UpdateDebug(const vision_tx_data_t *tx_data,
                                   bool usb_configured, bool host_ready)
{
  vision_snapshot_t snap;
  (void)Vision_GetSnapshot(vision, &snap);

  g_vision_debug.usb_configured = usb_configured ? 1u : 0u;
  g_vision_debug.host_ready = host_ready ? 1u : 0u;
  g_vision_debug.vision_online = snap.online ? 1u : 0u;
  g_vision_debug.rx_mode = snap.data.mode;
  g_vision_debug.tx_yaw_deg =
      (tx_data != NULL) ? (tx_data->yaw * VISION_RAD_TO_DEG) : 0.0f;
  g_vision_debug.tx_pitch_deg =
      (tx_data != NULL) ? (tx_data->pitch * VISION_RAD_TO_DEG) : 0.0f;
  g_vision_debug.tx_bullet_speed =
      (tx_data != NULL) ? tx_data->bullet_speed : 0.0f;
  g_vision_debug.rx_yaw_deg = snap.data.yaw * VISION_RAD_TO_DEG;
  g_vision_debug.rx_pitch_deg = snap.data.pitch * VISION_RAD_TO_DEG;
  g_vision_debug.rx_yaw_vel_dps = snap.data.yaw_vel * VISION_RAD_TO_DEG;
  g_vision_debug.rx_pitch_vel_dps = snap.data.pitch_vel * VISION_RAD_TO_DEG;
  g_vision_debug.rx_ok_count = snap.stats.rx_ok_count;
  g_vision_debug.rx_crc_err_count = snap.stats.rx_crc_err_count;
  g_vision_debug.tx_ok_count = snap.stats.tx_ok_count;
  g_vision_debug.tx_busy_count = snap.stats.tx_busy_count;
  g_vision_debug.tx_err_count = snap.stats.tx_err_count;
  g_vision_debug.tx_timestamp_us =
      (tx_data != NULL) ? tx_data->timestamp_us : 0u;
}

//! 周期性输出视觉收发状态摘要到 RTT（需要调试时将 VISION_STATUS_LOG_ENABLED 置 1）。
static void VisionTask_LogStatus(const vision_tx_data_t *tx_data,
                                 const char *q_source)
{
#if VISION_STATUS_LOG_ENABLED
  vision_snapshot_t snap;
  (void)Vision_GetSnapshot(vision, &snap);

  LOG_INFO("视觉TX",
           "mode=%u src=%s q_x1000=[%d,%d,%d,%d] yaw_deg_x100=%d "
           "pitch_deg_x100=%d yaw_vel_mrad=%d pitch_vel_mrad=%d",
           (unsigned)tx_data->mode, q_source,
           (int)(tx_data->q[0] * 1000.0f), (int)(tx_data->q[1] * 1000.0f),
           (int)(tx_data->q[2] * 1000.0f), (int)(tx_data->q[3] * 1000.0f),
           (int)(tx_data->yaw * VISION_RAD_TO_DEG * 100.0f),
           (int)(tx_data->pitch * VISION_RAD_TO_DEG * 100.0f),
           (int)(tx_data->yaw_vel * 1000.0f),
           (int)(tx_data->pitch_vel * 1000.0f));

  LOG_INFO("视觉RX",
           "online=%u mode=%u yaw_deg_x100=%d pitch_deg_x100=%d "
           "yaw_vel_mrad=%d pitch_vel_mrad=%d ok=%u crc_err=%u inv=%u "
           "ovf=%u tx_ok=%u tx_busy=%u",
           snap.online ? 1u : 0u, (unsigned)snap.data.mode,
           (int)(snap.data.yaw * VISION_RAD_TO_DEG * 100.0f),
           (int)(snap.data.pitch * VISION_RAD_TO_DEG * 100.0f),
           (int)(snap.data.yaw_vel * 1000.0f),
           (int)(snap.data.pitch_vel * 1000.0f),
           (unsigned)snap.stats.rx_ok_count,
           (unsigned)snap.stats.rx_crc_err_count,
           (unsigned)snap.stats.rx_invalid_count,
           (unsigned)snap.stats.rx_overflow_count,
           (unsigned)snap.stats.tx_ok_count,
           (unsigned)snap.stats.tx_busy_count);
#else
  RM_UNUSED(tx_data);
  RM_UNUSED(q_source);
#endif
}

// ==================== FreeRTOS 任务入口 ====================

//! 视觉 FreeRTOS 任务：绑定 STM32H7 USB CDC（hUsbDeviceHS），实时解包视觉指令并 500Hz 发送云台姿态。
void vision_task(void *argument)
{
  RM_UNUSED(argument);

  LOG_DEBUG("视觉任务", "任务开始初始化视觉通信 (USB CDC HS/FS PHY)");
  static Vision_t vision_instance;
  err_t status = Vision_Init(&vision_instance, &hUsbDeviceHS);
  vision_instance.thread_alert = xTaskGetCurrentTaskHandle();

  if (status == OK) {
    status = Vision_Start(&vision_instance);
  }
  if (status != OK) {
    vision = NULL;
    LOG_ERROR("视觉任务", "USB CDC 视觉通信启动失败，错误码=%d", (int)status);
    VERIFY(status == OK);
    vTaskDelete(NULL);
    return;
  }

  /* 启动完全成功后才对外发布全局句柄。 */
  vision = &vision_instance;
  LOG_INFO("视觉任务",
           "USB CDC 视觉通信已就绪（等待主机枚举 /dev/ttyACM*），发送周期=%ums，离线超时=%ums",
           (unsigned)VISION_TX_PERIOD_MS, (unsigned)VISION_OFFLINE_TIMEOUT_MS);

  uint32_t next_tx_ms = HAL_GetTick();
  uint32_t last_tx_err_log_ms = 0u;
  uint32_t last_status_log_ms = 0u;
  bool status_logged = false;
  bool last_usb_configured = false;
  bool last_host_ready = false;
  err_t last_tx_error = OK;

  for (;;) {
    const uint32_t now_ms = HAL_GetTick();
    const int32_t remain_ms = (int32_t)(next_tx_ms - now_ms);
    if (remain_ms > 0) {
      Vision_Update(vision, (uint32_t)remain_ms);
      VisionTask_ApplyTargetToGimbal();
      continue;
    }

    /* 到达发送时刻：先非阻塞排空最新 RX 字节，再按 USB 枚举与主机打开串口状态决定是否发送姿态帧。 */
    Vision_Update(vision, 0u);
    VisionTask_ApplyTargetToGimbal();

    const bool usb_configured = Vision_IsUsbConfigured(vision);
    const bool host_ready = Vision_IsHostReady(vision);
    if (usb_configured != last_usb_configured) {
      last_usb_configured = usb_configured;
      if (usb_configured) {
        LOG_INFO("视觉任务", "USB CDC 已连接并枚举完成，等待主机打开串口 (DTR)");
      } else {
        LOG_WARN("视觉任务", "USB CDC 未连接或已断开，暂停发送并等待重连");
      }
    }
    if (host_ready != last_host_ready) {
      last_host_ready = host_ready;
      if (host_ready) {
        LOG_INFO("视觉任务", "主机已打开视觉串口，开始 500Hz 发送云台姿态帧");
      } else if (usb_configured) {
        LOG_INFO("视觉任务", "主机已关闭视觉串口，暂停发送等待重连");
      }
    }

    if (host_ready) {
      vision_tx_data_t tx_data;
      const char *q_source = "DEFAULT";
      VisionTask_FillTxFromImu485(&tx_data, &q_source);

      status = Vision_Send(vision, &tx_data);
      const uint32_t tx_done_ms = HAL_GetTick();
      if ((status != OK) && (status != BUSY) &&
          ((status != last_tx_error) ||
           time_after_ms(tx_done_ms, last_tx_err_log_ms,
                         VISION_LOG_PERIOD_MS))) {
        LOG_WARN("视觉任务", "USB CDC 视觉帧发送失败，错误码=%d", (int)status);
        last_tx_error = status;
        last_tx_err_log_ms = tx_done_ms;
      } else if (status == OK) {
        last_tx_error = OK;
      }

      if (!status_logged ||
          time_after_ms(tx_done_ms, last_status_log_ms, VISION_LOG_PERIOD_MS)) {
        VisionTask_LogStatus(&tx_data, q_source);
        last_status_log_ms = tx_done_ms;
        status_logged = true;
      }
      VisionTask_UpdateDebug(&tx_data, usb_configured, true);
    } else {
      VisionTask_UpdateDebug(NULL, usb_configured, false);
    }

    next_tx_ms += VISION_TX_PERIOD_MS;
    if ((int32_t)(HAL_GetTick() - next_tx_ms) >= (int32_t)VISION_TX_PERIOD_MS) {
      next_tx_ms = HAL_GetTick() + VISION_TX_PERIOD_MS;
    }
  }
}
