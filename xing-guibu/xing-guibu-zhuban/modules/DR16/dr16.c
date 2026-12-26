#include "dr16.h"

#include <math.h>
#include <stdalign.h>
#include <string.h>

#include "comp_utils.h"

// ==================== DMA 缓冲与对象状态 ====================

static alignas(32) uint8_t
    dma_buffer_[BSP_UART_DMA_ALIGN_UP(DR16_FRAME_SIZE * 2U)] BSP_UART_DMA_SECTION;
static uint8_t dr16_rx_buffer_[DR16_FRAME_SIZE];
static uint8_t dr16_frame_accumulator_[DR16_FRAME_SIZE];
static size_t dr16_frame_accumulator_size_ = 0U;
static uint32_t dr16_last_rx_error_count_ = 0U;
static volatile bool frame_ready_ = false;
static DR16_t *instance_ = NULL;

// ==================== 原始帧校验与解析 ====================

//! 检查 DR16 原始通道值和拨杆值是否落在协议合法范围内。
static bool DR16_DataCorrupted(const dr16_data_t *dr16) {
  ASSERT(dr16);

  if ((dr16->ch_r_x < DR16_CH_VALUE_MIN) || (dr16->ch_r_x > DR16_CH_VALUE_MAX))
    return true;

  if ((dr16->ch_r_y < DR16_CH_VALUE_MIN) || (dr16->ch_r_y > DR16_CH_VALUE_MAX))
    return true;

  if ((dr16->ch_l_x < DR16_CH_VALUE_MIN) || (dr16->ch_l_x > DR16_CH_VALUE_MAX))
    return true;

  if ((dr16->ch_l_y < DR16_CH_VALUE_MIN) || (dr16->ch_l_y > DR16_CH_VALUE_MAX))
    return true;

  if (dr16->sw_l == CMD_SW_ERR)
    return true;

  if (dr16->sw_r == CMD_SW_ERR)
    return true;

  /* 校验拨轮通道（兼容无拨轮接收机的 0 值，以及正常范围 [364, 1684]），
   * 降低无帧头重同步误匹配率并杜绝错帧算出超大 ch_res 引发走火。 */
  if ((dr16->res != 0U) &&
      ((dr16->res < DR16_CH_VALUE_MIN) || (dr16->res > DR16_CH_VALUE_MAX)))
    return true;

  return false;
}

//! 将 18 字节原始帧解析为通用 cmd_rc_t，并把摇杆通道归一化到 [-1, 1]。
static err_t DR16_ParseRc(const dr16_data_t *dr16, cmd_rc_t *rc) {
  ASSERT(dr16);
  ASSERT(rc);

  if ((dr16 == NULL) || (rc == NULL)) {
    return PTR_NULL;
  }

  if (DR16_DataCorrupted(dr16)) {
    return FAILED;
  }

  cmd_rc_t parsed;
  memset(&parsed, 0, sizeof(parsed));

  const float full_range =
      (float)(DR16_CH_VALUE_MAX - DR16_CH_VALUE_MIN); // 归一化分母。

  parsed.ch.r.x =
      abs_clampf(2.0f * ((float)dr16->ch_r_x - DR16_CH_VALUE_MID) / full_range,
                 1.0f);
  parsed.ch.r.y =
      abs_clampf(2.0f * ((float)dr16->ch_r_y - DR16_CH_VALUE_MID) / full_range,
                 1.0f);
  parsed.ch.l.x =
      abs_clampf(2.0f * ((float)dr16->ch_l_x - DR16_CH_VALUE_MID) / full_range,
                 1.0f);
  parsed.ch.l.y =
      abs_clampf(2.0f * ((float)dr16->ch_l_y - DR16_CH_VALUE_MID) / full_range,
                 1.0f);

  parsed.sw_l = (cmd_switch_pos_t)dr16->sw_l;
  parsed.sw_r = (cmd_switch_pos_t)dr16->sw_r;

  parsed.mouse.x = dr16->x;
  parsed.mouse.y = dr16->y;
  parsed.mouse.z = dr16->z;
  parsed.mouse.click.l = dr16->press_l;
  parsed.mouse.click.r = dr16->press_r;

  parsed.key = dr16->key;
  parsed.res = dr16->res;
  parsed.ch_res =
      (dr16->res == 0U)
          ? 0.0f
          : abs_clampf(
                2.0f * ((float)dr16->res - DR16_CH_VALUE_MID) / full_range,
                1.0f);

  *rc = parsed;
  return OK;
}

// ==================== ISR 接收入口 ====================

//! 判断一段候选帧是否已经对齐到 DR16 协议边界。
//! 这里只做整数范围检查，避免在中断中执行浮点解析。
static bool DR16_FrameLooksValid(const uint8_t *data) {
  if (data == NULL) {
    return false;
  }

  dr16_data_t candidate;
  memcpy(&candidate, data, sizeof(candidate));
  return !DR16_DataCorrupted(&candidate);
}

//! RX DMA 接收回调（中断上下文）：接收任意长度片段并重同步完整帧。
//! IDLE、半传输和全传输事件的片段长度都可能不同，不能要求 size 恰好为 18。
static void DR16_RxCallback(uint8_t *data, size_t size) {
  if ((data == NULL) || (size == 0U)) {
    return;
  }

  if (instance_ != NULL) {
    const uint32_t rx_err_count = STM32UART_GetRxErrorCount(&instance_->uart_);
    if (rx_err_count != dr16_last_rx_error_count_) {
      dr16_last_rx_error_count_ = rx_err_count;
      dr16_frame_accumulator_size_ = 0U;
    }
  }

  for (size_t index = 0U; index < size; ++index) {
    dr16_frame_accumulator_[dr16_frame_accumulator_size_++] = data[index];

    if (dr16_frame_accumulator_size_ < DR16_FRAME_SIZE) {
      continue;
    }

    if (DR16_FrameLooksValid(dr16_frame_accumulator_)) {
      memcpy(dr16_rx_buffer_, dr16_frame_accumulator_, DR16_FRAME_SIZE);
      frame_ready_ = true;

      if ((instance_ != NULL) && (instance_->thread_alert != NULL)) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        xTaskNotifyFromISR(instance_->thread_alert, SIGNAL_DR16_RAW_REDY,
                           eSetBits, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
      }
      dr16_frame_accumulator_size_ = 0U;
    } else {
      /* 丢弃一个字节后继续尝试，支持从任意 DMA/上电偏移恢复。 */
      memmove(dr16_frame_accumulator_, dr16_frame_accumulator_ + 1U,
              DR16_FRAME_SIZE - 1U);
      dr16_frame_accumulator_size_ = DR16_FRAME_SIZE - 1U;
    }
  }
}

// ==================== 初始化与任务周期处理 ====================

//! 初始化 DR16 对象，绑定 UART RX DMA 和接收回调。
err_t DR16_Init(DR16_t *self, UART_HandleTypeDef *uart_handle) {
  if (self == NULL) {
    return PTR_NULL;
  }

  memset(self, 0, sizeof(*self));
  dr16_frame_accumulator_size_ = 0U;
  dr16_last_rx_error_count_ = 0U;
  frame_ready_ = false;
  self->switch_required = pdFALSE;
  self->online_ = false;
  self->init_error_ = STM32UART_Init(
      &self->uart_, uart_handle,
      (BSP_UART_RawData_t){dma_buffer_, sizeof(dma_buffer_)}, DR16_RxCallback);
  instance_ = self;
  return self->init_error_;
}

//! 启动 DR16 UART DMA 接收。
err_t DR16_Start(DR16_t *self) {
  if (self == NULL) {
    return PTR_NULL;
  }
  if (self->init_error_ != OK) {
    return self->init_error_;
  }
  return STM32UART_SetRxDMA(&self->uart_);
}

//! 等待一帧 DR16 数据；超时或解析失败时清零命令并标记离线。
void DR16_Update(DR16_t *self, uint32_t timeout_ms) {
  if (self == NULL) {
    return;
  }

  /* 若当前在线，按剩余超时窗口等待；避免通知合并导致的立即返回误判离线。 */
  uint32_t wait_ms = (timeout_ms > 0U) ? timeout_ms : 1U;
  if (self->online_) {
    const int32_t elapsed = (int32_t)(HAL_GetTick() - self->last_rx_ms_);
    if (elapsed >= (int32_t)timeout_ms) {
      wait_ms = 1U;
    } else if (elapsed > 0) {
      wait_ms = timeout_ms - (uint32_t)elapsed;
    }
  }

  uint32_t notify_value = 0;
  (void)xTaskNotifyWait(0U, SIGNAL_DR16_RAW_REDY,
                        &notify_value, pdMS_TO_TICKS(wait_ms));

  /* 标志检查、快照复制和标志清除必须一起完成，防止接收 ISR
   * 在复制过程中改写快照，或其新帧标志被任务误清除。 */
  taskENTER_CRITICAL();
  bool ready = frame_ready_;
  if (ready) {
    memcpy(&self->dr16_data_, dr16_rx_buffer_, DR16_FRAME_SIZE);
    frame_ready_ = false;
  }
  taskEXIT_CRITICAL();

  const uint32_t now_ms = HAL_GetTick();
  if (ready) {
    cmd_rc_t parsed;
    if (DR16_ParseRc(&self->dr16_data_, &parsed) == OK) {
      taskENTER_CRITICAL();
      self->dr16_cmd = parsed;
      self->last_rx_ms_ = now_ms;
      self->online_ = true;
      taskEXIT_CRITICAL();
    } else {
      /* 收到完整但非法的候选帧时立即在临界区内进入安全离线状态。 */
      taskENTER_CRITICAL();
      self->online_ = false;
      memset(&self->dr16_cmd, 0, sizeof(self->dr16_cmd));
      taskEXIT_CRITICAL();
    }
  } else if (!self->online_ ||
             time_after_ms(now_ms, self->last_rx_ms_, timeout_ms)) {
    /* 仅当真正超过 timeout_ms 未收到合法帧时才置离线，屏蔽合并通知造成的假离线。 */
    taskENTER_CRITICAL();
    self->online_ = false;
    memset(&self->dr16_cmd, 0, sizeof(self->dr16_cmd));
    taskEXIT_CRITICAL();
  }

  /* 若 ISR 恢复因突发限流延后，则在任务上下文兜底重启接收。 */
  if (STM32UART_GetLastError(&self->uart_) != OK) {
    taskENTER_CRITICAL();
    dr16_frame_accumulator_size_ = 0U;
    dr16_last_rx_error_count_ = STM32UART_GetRxErrorCount(&self->uart_);
    taskEXIT_CRITICAL();
    (void)STM32UART_RestartRxDMA(&self->uart_);
  }
}

static bool DR16_CmdFieldsFinite(const cmd_rc_t *cmd) {
  return (cmd != NULL) && isfinite(cmd->ch.l.x) && isfinite(cmd->ch.l.y) &&
         isfinite(cmd->ch.r.x) && isfinite(cmd->ch.r.y) &&
         isfinite(cmd->ch_res);
}

bool DR16_GetSnapshot(const DR16_t *self, cmd_rc_t *out) {
  if (out != NULL) {
    memset(out, 0, sizeof(*out));
  }
  if (self == NULL) {
    return false;
  }

  cmd_rc_t snap;
  bool online = false;
  taskENTER_CRITICAL();
  online = self->online_;
  snap = self->dr16_cmd;
  taskEXIT_CRITICAL();

  if (!online || !DR16_CmdFieldsFinite(&snap)) {
    return false;
  }
  if (out != NULL) {
    *out = snap;
  }
  return true;
}

bool DR16_CommandValid(const DR16_t *self) {
  return DR16_GetSnapshot(self, NULL);
}
