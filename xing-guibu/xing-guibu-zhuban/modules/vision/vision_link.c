#include "vision_link.h"

#include <math.h>
#include <string.h>

#include "comp_utils.h"
#include "crc_ref.h"

// ==================== 环形 FIFO 与对象状态 ====================

#define VISION_RX_FIFO_MASK (VISION_RX_FIFO_SIZE - 1u)

_Static_assert(sizeof(float) == sizeof(uint32_t),
               "Vision protocol requires 32-bit IEEE754 float");
_Static_assert((VISION_RX_FIFO_SIZE & VISION_RX_FIFO_MASK) == 0u,
               "VISION_RX_FIFO_SIZE must be a power of two");

static uint8_t vision_rx_fifo_[VISION_RX_FIFO_SIZE];
static volatile uint16_t rx_head_ = 0u;
static volatile uint16_t rx_tail_ = 0u;
static volatile bool rx_fifo_overflowed_ = false;
static volatile uint32_t rx_fifo_overflow_count_ = 0u;

static Vision_t *instance_ = NULL;

// ==================== 字节序与数据校验工具 ====================

//! 过滤非有限浮点数，避免 NaN/Inf 污染协议帧或控制环。
static float Vision_SanitizeFloat(float value)
{
  return isfinite(value) ? value : 0.0f;
}

//! 按小端序写入 16 位无符号整数。
static void Vision_WriteU16LE(uint8_t *out, uint16_t value)
{
  out[0] = (uint8_t)(value & 0xFFu);
  out[1] = (uint8_t)((value >> 8u) & 0xFFu);
}

//! 按小端序写入 32 位无符号整数。
static void Vision_WriteU32LE(uint8_t *out, uint32_t value)
{
  out[0] = (uint8_t)(value & 0xFFu);
  out[1] = (uint8_t)((value >> 8u) & 0xFFu);
  out[2] = (uint8_t)((value >> 16u) & 0xFFu);
  out[3] = (uint8_t)((value >> 24u) & 0xFFu);
}

//! 按小端序写入 32 位 IEEE754 浮点数。
static void Vision_WriteFloatLE(uint8_t *out, float value)
{
  uint32_t bits = 0u;
  memcpy(&bits, &value, sizeof(bits));
  out[0] = (uint8_t)(bits & 0xFFu);
  out[1] = (uint8_t)((bits >> 8u) & 0xFFu);
  out[2] = (uint8_t)((bits >> 16u) & 0xFFu);
  out[3] = (uint8_t)((bits >> 24u) & 0xFFu);
}

//! 按小端序读取 32 位 IEEE754 浮点数。
static float Vision_ReadFloatLE(const uint8_t *in)
{
  const uint32_t bits = ((uint32_t)in[0]) | ((uint32_t)in[1] << 8u) |
                        ((uint32_t)in[2] << 16u) | ((uint32_t)in[3] << 24u);
  float value = 0.0f;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

//! 检查当前时刻相对最近一帧有效接收是否仍在在线超时范围内（兼容 tick 回绕及 ISR 刚更新）。
static bool Vision_IsFresh(bool has_valid_rx, uint32_t last_rx_ms,
                           uint32_t now_ms)
{
  return has_valid_rx &&
         time_within_ms(now_ms, last_rx_ms, VISION_OFFLINE_TIMEOUT_MS);
}

// ==================== ISR 到任务环形 FIFO ====================

static uint16_t Vision_NextRxIndex(uint16_t index)
{
  return (uint16_t)((index + 1u) & VISION_RX_FIFO_MASK);
}

static void Vision_PushRxByteFromISR(uint8_t byte)
{
  const uint16_t head = rx_head_;
  const uint16_t next_head = Vision_NextRxIndex(head);

  if (next_head == rx_tail_) {
    rx_fifo_overflowed_ = true;
    ++rx_fifo_overflow_count_;
    return;
  }

  vision_rx_fifo_[head] = byte;
  rx_head_ = next_head;
}

static bool Vision_PopRxBatch(uint8_t *buf, uint16_t capacity, uint16_t *count)
{
  if ((buf == NULL) || (count == NULL) || (capacity == 0u)) {
    return false;
  }

  *count = 0u;
  taskENTER_CRITICAL();
  while ((rx_tail_ != rx_head_) && (*count < capacity)) {
    buf[*count] = vision_rx_fifo_[rx_tail_];
    rx_tail_ = Vision_NextRxIndex(rx_tail_);
    ++(*count);
  }
  taskEXIT_CRITICAL();

  return (*count > 0u);
}

static bool Vision_ConsumeRxOverflow(void)
{
  taskENTER_CRITICAL();
  const bool overflowed = rx_fifo_overflowed_;
  rx_fifo_overflowed_ = false;
  taskEXIT_CRITICAL();
  return overflowed;
}

static void Vision_ClearRxFifo(void)
{
  taskENTER_CRITICAL();
  rx_tail_ = rx_head_;
  taskEXIT_CRITICAL();
}

// ==================== 29 字节接收流式解包与 47 字节打包 ====================

static void Vision_ResetParser(Vision_t *self)
{
  if (self != NULL) {
    self->rx_frame_len_ = 0u;
  }
}

//! CRC 校验失败后在当前 29 字节内滑窗查找下一个 'S','P'（或末尾孤立 'S'），避免假帧头吞掉真帧。
static void Vision_ResyncAfterBadFrame(Vision_t *self)
{
  for (uint16_t pos = 1u; pos < VISION_RX_FRAME_SIZE; ++pos) {
    if (self->rx_frame_[pos] != VISION_FRAME_HEAD_0) {
      continue;
    }

    if ((pos + 1u) < VISION_RX_FRAME_SIZE) {
      if (self->rx_frame_[pos + 1u] == VISION_FRAME_HEAD_1) {
        const uint16_t remain = (uint16_t)(VISION_RX_FRAME_SIZE - pos);
        memmove(self->rx_frame_, self->rx_frame_ + pos, remain);
        self->rx_frame_len_ = remain;
        return;
      }
    } else {
      self->rx_frame_[0] = VISION_FRAME_HEAD_0;
      self->rx_frame_len_ = 1u;
      return;
    }
  }

  self->rx_frame_len_ = 0u;
}

//! 校验并解码一帧已拼满的 29 字节 VisionToGimbal 数据。
static void Vision_ConsumeCompleteFrame(Vision_t *self)
{
  if (Verify_CRC16_Check_Sum(self->rx_frame_, VISION_RX_FRAME_SIZE) != TRUE) {
    taskENTER_CRITICAL();
    ++self->stats_.rx_crc_err_count;
    taskEXIT_CRITICAL();
    Vision_ResyncAfterBadFrame(self);
    return;
  }

  vision_rx_data_t parsed;
  parsed.mode = self->rx_frame_[2];
  parsed.yaw = Vision_ReadFloatLE(&self->rx_frame_[3]);
  parsed.yaw_vel = Vision_ReadFloatLE(&self->rx_frame_[7]);
  parsed.yaw_acc = Vision_ReadFloatLE(&self->rx_frame_[11]);
  parsed.pitch = Vision_ReadFloatLE(&self->rx_frame_[15]);
  parsed.pitch_vel = Vision_ReadFloatLE(&self->rx_frame_[19]);
  parsed.pitch_acc = Vision_ReadFloatLE(&self->rx_frame_[23]);

  const bool valid =
      (parsed.mode <= (uint8_t)VISION_RX_MODE_CTRL_FIRE) &&
      isfinite(parsed.yaw) && isfinite(parsed.yaw_vel) &&
      isfinite(parsed.yaw_acc) && isfinite(parsed.pitch) &&
      isfinite(parsed.pitch_vel) && isfinite(parsed.pitch_acc);

  if (valid) {
    const uint32_t now_ms = HAL_GetTick();
    taskENTER_CRITICAL();
    self->rx_data = parsed;
    self->has_valid_rx_ = true;
    self->last_rx_ms_ = now_ms;
    self->online_ = true;
    ++self->stats_.rx_ok_count;
    taskEXIT_CRITICAL();
  } else {
    taskENTER_CRITICAL();
    ++self->stats_.rx_invalid_count;
    taskEXIT_CRITICAL();
  }

  self->rx_frame_len_ = 0u;
}

//! 逐字节推进 29 字节流式帧同步状态机。
static void Vision_FeedRxByte(Vision_t *self, uint8_t byte)
{
  if (self->rx_frame_len_ == 0u) {
    if (byte == VISION_FRAME_HEAD_0) {
      self->rx_frame_[0] = byte;
      self->rx_frame_len_ = 1u;
    }
    return;
  }

  if (self->rx_frame_len_ == 1u) {
    if (byte == VISION_FRAME_HEAD_1) {
      self->rx_frame_[1] = byte;
      self->rx_frame_len_ = 2u;
    } else if (byte == VISION_FRAME_HEAD_0) {
      self->rx_frame_[0] = byte;
      self->rx_frame_len_ = 1u;
    } else {
      self->rx_frame_len_ = 0u;
    }
    return;
  }

  self->rx_frame_[self->rx_frame_len_++] = byte;
  if (self->rx_frame_len_ >= VISION_RX_FRAME_SIZE) {
    Vision_ConsumeCompleteFrame(self);
  }
}

//! 按 GimbalToVision 47 字节 packed 布局构帧并追加 CRC16。
static void Vision_PackTxFrame(const vision_tx_data_t *tx_data,
                               uint8_t frame[VISION_TX_FRAME_SIZE])
{
  float q[4] = {
      Vision_SanitizeFloat(tx_data->q[0]),
      Vision_SanitizeFloat(tx_data->q[1]),
      Vision_SanitizeFloat(tx_data->q[2]),
      Vision_SanitizeFloat(tx_data->q[3]),
  };
  const float norm_sq =
      (q[0] * q[0]) + (q[1] * q[1]) + (q[2] * q[2]) + (q[3] * q[3]);
  if (isfinite(norm_sq) && (norm_sq > 1e-6f)) {
    const float inv_norm = 1.0f / sqrtf(norm_sq);
    q[0] *= inv_norm;
    q[1] *= inv_norm;
    q[2] *= inv_norm;
    q[3] *= inv_norm;
  } else {
    q[0] = 1.0f;
    q[1] = 0.0f;
    q[2] = 0.0f;
    q[3] = 0.0f;
  }

  memset(frame, 0, VISION_TX_FRAME_SIZE);
  frame[0] = VISION_FRAME_HEAD_0;
  frame[1] = VISION_FRAME_HEAD_1;
  frame[2] = tx_data->mode;
  Vision_WriteFloatLE(&frame[3], q[0]);
  Vision_WriteFloatLE(&frame[7], q[1]);
  Vision_WriteFloatLE(&frame[11], q[2]);
  Vision_WriteFloatLE(&frame[15], q[3]);
  Vision_WriteFloatLE(&frame[19], Vision_SanitizeFloat(tx_data->yaw));
  Vision_WriteFloatLE(&frame[23], Vision_SanitizeFloat(tx_data->yaw_vel));
  Vision_WriteFloatLE(&frame[27], Vision_SanitizeFloat(tx_data->pitch));
  Vision_WriteFloatLE(&frame[31], Vision_SanitizeFloat(tx_data->pitch_vel));
  Vision_WriteFloatLE(&frame[35], Vision_SanitizeFloat(tx_data->bullet_speed));
  Vision_WriteU16LE(&frame[39], tx_data->bullet_count);
  Vision_WriteU32LE(&frame[41], tx_data->timestamp_us);
  Append_CRC16_Check_Sum(frame, VISION_TX_FRAME_SIZE);
}

// ==================== USB CDC 中断接收入口 ====================

//! USB CDC OUT 接收回调（OTG_HS_IRQHandler 上下文）：将字节写入 FIFO 并通知任务解析。
static void Vision_RxCallback(uint8_t *data, size_t size)
{
  if ((data == NULL) || (size == 0u) || (instance_ == NULL) ||
      !instance_->started_) {
    return;
  }

  for (size_t i = 0u; i < size; ++i) {
    Vision_PushRxByteFromISR(data[i]);
  }

  if (instance_->thread_alert != NULL) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xTaskNotifyFromISR(instance_->thread_alert, SIGNAL_VISION_RAW_READY,
                       eSetBits, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  }
}

// ==================== 初始化与任务周期处理 ====================

err_t Vision_Init(Vision_t *self, USBD_HandleTypeDef *usb_handle)
{
  if ((self == NULL) || (usb_handle == NULL)) {
    return PTR_NULL;
  }

  memset(self, 0, sizeof(*self));
  rx_head_ = 0u;
  rx_tail_ = 0u;
  rx_fifo_overflowed_ = false;
  rx_fifo_overflow_count_ = 0u;

  self->init_error_ =
      STM32USB_Init(&self->usb_, usb_handle, Vision_RxCallback, NULL);
  instance_ = self;
  return self->init_error_;
}

err_t Vision_Start(Vision_t *self)
{
  if (self == NULL) {
    return PTR_NULL;
  }
  if (self->init_error_ != OK) {
    return self->init_error_;
  }

  taskENTER_CRITICAL();
  rx_head_ = 0u;
  rx_tail_ = 0u;
  rx_fifo_overflowed_ = false;
  rx_fifo_overflow_count_ = 0u;
  self->started_ = true;
  taskEXIT_CRITICAL();
  Vision_ResetParser(self);
  return OK;
}

bool Vision_IsUsbConfigured(const Vision_t *self)
{
  if (self == NULL) {
    return false;
  }
  return STM32USB_IsConfigured(&self->usb_);
}

bool Vision_IsHostReady(const Vision_t *self)
{
  if (self == NULL) {
    return false;
  }
  return STM32USB_IsHostReady(&self->usb_);
}

void Vision_Update(Vision_t *self, uint32_t timeout_ms)
{
  if (self == NULL) {
    return;
  }

  (void)xTaskNotifyWait(0u, SIGNAL_VISION_RAW_READY, NULL,
                        pdMS_TO_TICKS(timeout_ms));

  if (!STM32USB_IsConfigured(&self->usb_)) {
    Vision_ClearRxFifo();
    Vision_ResetParser(self);
  } else {
    if (Vision_ConsumeRxOverflow()) {
      Vision_ClearRxFifo();
      Vision_ResetParser(self);
    }

    uint8_t local_buf[VISION_RX_BATCH_LEN];
    uint16_t count = 0u;
    while (Vision_PopRxBatch(local_buf, (uint16_t)sizeof(local_buf), &count)) {
      for (uint16_t i = 0u; i < count; ++i) {
        Vision_FeedRxByte(self, local_buf[i]);
      }
    }

    if (Vision_ConsumeRxOverflow()) {
      Vision_ClearRxFifo();
      Vision_ResetParser(self);
    }
  }

  const uint32_t now_ms = HAL_GetTick();
  taskENTER_CRITICAL();
  self->stats_.rx_overflow_count = rx_fifo_overflow_count_;
  if (!STM32USB_IsConfigured(&self->usb_) ||
      !Vision_IsFresh(self->has_valid_rx_, self->last_rx_ms_, now_ms)) {
    self->online_ = false;
    memset(&self->rx_data, 0, sizeof(self->rx_data));
  }
  taskEXIT_CRITICAL();
}

// ==================== 公有接口 ====================

err_t Vision_Send(Vision_t *self, const vision_tx_data_t *tx_data)
{
  if ((self == NULL) || (tx_data == NULL)) {
    return PTR_NULL;
  }
  if (!self->started_ || !STM32USB_IsConfigured(&self->usb_)) {
    return STATE_ERR;
  }

  uint8_t frame[VISION_TX_FRAME_SIZE];
  Vision_PackTxFrame(tx_data, frame);

  const err_t status =
      STM32USB_Write(&self->usb_, frame, VISION_TX_FRAME_SIZE);
  taskENTER_CRITICAL();
  if (status == OK) {
    ++self->stats_.tx_ok_count;
  } else if (status == BUSY) {
    ++self->stats_.tx_busy_count;
  } else {
    ++self->stats_.tx_err_count;
  }
  taskEXIT_CRITICAL();
  return status;
}

bool Vision_GetSnapshot(const Vision_t *self, vision_snapshot_t *out)
{
  if ((self == NULL) || (out == NULL)) {
    return false;
  }

  const uint32_t now_ms = HAL_GetTick();
  taskENTER_CRITICAL();
  const bool fresh =
      Vision_IsFresh(self->has_valid_rx_, self->last_rx_ms_, now_ms);
  out->online = fresh && self->online_;
  out->last_rx_ms = self->last_rx_ms_;
  out->stats = self->stats_;
  out->stats.rx_overflow_count = rx_fifo_overflow_count_;
  if (out->online) {
    out->data = self->rx_data;
  } else {
    memset(&out->data, 0, sizeof(out->data));
  }
  taskEXIT_CRITICAL();

  return out->online;
}

void Vision_EulerRadToQuat(float roll_rad, float pitch_rad, float yaw_rad,
                           float q_out[4])
{
  if (q_out == NULL) {
    return;
  }

  const float cr = cosf(roll_rad * 0.5f);
  const float sr = sinf(roll_rad * 0.5f);
  const float cp = cosf(pitch_rad * 0.5f);
  const float sp = sinf(pitch_rad * 0.5f);
  const float cy = cosf(yaw_rad * 0.5f);
  const float sy = sinf(yaw_rad * 0.5f);

  q_out[0] = (cr * cp * cy) + (sr * sp * sy);
  q_out[1] = (sr * cp * cy) - (cr * sp * sy);
  q_out[2] = (cr * sp * cy) + (sr * cp * sy);
  q_out[3] = (cr * cp * sy) - (sr * sp * cy);
}

void Vision_QuatToYawPitchRad(const float q[4], float *yaw_rad,
                              float *pitch_rad)
{
  if ((q == NULL) || (yaw_rad == NULL) || (pitch_rad == NULL)) {
    return;
  }

  const float w = q[0];
  const float x = q[1];
  const float y = q[2];
  const float z = q[3];
  float sinp = 2.0f * ((w * y) - (z * x));
  if (sinp > 1.0f) {
    sinp = 1.0f;
  } else if (sinp < -1.0f) {
    sinp = -1.0f;
  }
  *pitch_rad = asinf(sinp);
  *yaw_rad =
      atan2f(2.0f * ((w * z) + (x * y)), 1.0f - (2.0f * ((y * y) + (z * z))));
}
