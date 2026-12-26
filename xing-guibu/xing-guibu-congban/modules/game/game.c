// 游戏遥控接收模块 - 使用 UART BSP 循环 DMA 接收裁判系统字节流

#include "game.h"

#include <stdalign.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "comp_utils.h"
#include "crc_ref.h"

#define GAME_RX_BATCH_LEN GAME_RX_DMA_BUF_SIZE

CommuniCateTypeDef custom_robot_data;

static alignas(32) uint8_t
    game_rx_dma_buff_[BSP_UART_DMA_ALIGN_UP(GAME_RX_DMA_BUF_SIZE)]
        BSP_UART_DMA_SECTION;
static Game_t *instance_ = NULL;
static uint32_t game_last_rx_error_count_ = 0U;
static volatile bool game_stash_reset_pending_ = false;
static volatile bool game_shoot_speed_valid_ = false;
static volatile float game_shoot_speed_mps_ = 0.0f;
static volatile uint32_t game_shoot_speed_tick_ms_ = 0U;
static volatile bool game_rx_valid_ = false;
static volatile uint32_t game_last_rx_tick_ms_ = 0U;

/**
 * @brief 计算遥控器数据帧的总长度
 *
 * 此函数根据数据帧头部的信息计算整个数据帧的长度，
 * 包括帧头、有效载荷、命令ID和帧尾的总和。
 *
 * @param frame 指向数据帧起始位置的指针
 * @return size_t 返回计算得出的数据帧总长度
 *
 * @note 数据帧格式为：帧头(HEAD) + 数据长度字段 + 命令ID + 有效载荷 + 帧尾(TAIL)
 *       其中数据长度字段指示了有效载荷的长度
 */
static size_t Game_GetFrameLen(const uint8_t *frame)
{
  // 从数据帧中提取有效载荷长度信息
  // 数据长度字段是两个字节，低位在前，高位在后
  uint16_t payload_len =
      (uint16_t)(frame[DATA_LENGTH] | // 低字节
                 ((uint16_t)frame[DATA_LENGTH + 1U] << 8U)); // 高字节左移8位
  // 计算总帧长 = 有效载荷长度 + 帧头长度 + 命令ID长度 + 帧尾长度
  return (size_t)payload_len + Frame_header_LEN + CMD_ID_LEN +
         Frame_tail_LEN;
}

//! 计算环形 FIFO 下一个索引。
static uint16_t Game_NextRxIndex(uint16_t index)
{
  ++index;
  if (index >= GAME_RX_FIFO_LEN) {
    index = 0U;
  }
  return index;
}

//! 重置半包/粘包暂存状态。
static void Game_ResetStash(Game_t *self)
{
  if (self == NULL) {
    return;
  }
  self->stash_len = 0U;
}

//! 从 ISR 写入接收 FIFO，满时标记溢出并丢弃当前字节。
static void Game_PushRxByteFromISR(Game_t *self, uint8_t byte)
{
  if (self == NULL) {
    return;
  }

  const uint16_t head = self->rx_head;
  const uint16_t next_head = Game_NextRxIndex(head);

  if (next_head == self->rx_tail) {
    self->rx_fifo_overflowed = true;
    ++self->rx_fifo_overflow_count;
    return;
  }

  self->rx_fifo[head] = byte;
  self->rx_head = next_head;
}

//! 在任务上下文批量取出 FIFO 数据，返回是否取到数据。
static bool Game_PopRxBatch(Game_t *self, uint8_t *buf, uint16_t capacity,
                            uint16_t *count)
{
  if ((self == NULL) || (buf == NULL) || (count == NULL) ||
      (capacity == 0U)) {
    return false;
  }

  *count = 0U;
  taskENTER_CRITICAL();
  while ((self->rx_tail != self->rx_head) && (*count < capacity)) {
    buf[*count] = self->rx_fifo[self->rx_tail];
    self->rx_tail = Game_NextRxIndex(self->rx_tail);
    ++(*count);
  }
  taskEXIT_CRITICAL();

  return (*count > 0U);
}

//! 消费并清除 RX FIFO 溢出标志。
static bool Game_ConsumeRxOverflow(Game_t *self)
{
  if (self == NULL) {
    return false;
  }

  taskENTER_CRITICAL();
  const bool overflowed = self->rx_fifo_overflowed;
  self->rx_fifo_overflowed = false;
  taskEXIT_CRITICAL();
  return overflowed;
}

//! 清空软件 FIFO：直接追平 tail 到当前 head。
static void Game_ClearRxFifo(Game_t *self)
{
  if (self == NULL) {
    return;
  }

  taskENTER_CRITICAL();
  self->rx_tail = self->rx_head;
  taskEXIT_CRITICAL();
}

/**
 * @brief 处理远程控制数据字节流
 * @param self 裁判系统接收对象
 * @param chunk 待处理的数据块指针
 * @param chunk_len 数据块长度
 *
 * 此函数负责接收并解析远程控制数据，包括粘包处理、帧同步和数据校验
 */
static void Game_FeedBytes(Game_t *self, const uint8_t *chunk,
                           size_t chunk_len)
{
  uint8_t work_buf[GAME_STASH_CAPACITY + GAME_RX_BATCH_LEN]; // 工作缓冲区
  size_t total = 0U;                                        // 总数据长度
  size_t pos = 0U;                                          // 当前处理位置

  if ((self == NULL) || (chunk == NULL) || (chunk_len == 0U) ||
      (self->target == NULL)) {
    return; // 参数检查：如果数据块为空、长度为0或目标对象为空，则直接返回
  }

  if (self->stash_len > 0U) {
    // 如果存在之前未处理完的数据（粘包），先复制到工作缓冲区
    memcpy(work_buf, self->stash, self->stash_len);
    total = self->stash_len;
  }

  if (chunk_len > (sizeof(work_buf) - total)) {
    // 防止缓冲区溢出，限制本次处理的数据长度
    chunk_len = sizeof(work_buf) - total;
  }

  memcpy(work_buf + total, chunk, chunk_len); // 将新数据追加到工作缓冲区
  total += chunk_len;

  while (pos < total) {
    size_t remain = total - pos; // 剩余待处理数据长度

    if (work_buf[pos] != JUDGE_System_FH) {
      // 寻找帧头标识符，如果不是帧头则继续搜索
      pos++;
      continue;
    }

    if (remain < Frame_header_LEN) {
      // 帧头 5 字节尚未收齐，留到下一批数据拼接
      break;
    }

    /* 先校验 5 字节帧头 CRC8：若为载荷内假 0xA5，立即仅滑动 1 字节重同步，
     * 绝不按伪造长度跳步吞掉紧跟其后的真帧。 */
    if (Verify_CRC8_Check_Sum(&work_buf[pos], Frame_header_LEN) != TRUE) {
      pos++;
      continue;
    }

    size_t frame_len = Game_GetFrameLen(&work_buf[pos]); // 获取帧长度

    if ((frame_len < GAME_MIN_FRAME_LEN) ||
        (frame_len > GAME_MAX_FRAME_LEN)) {
      pos++;
      continue;
    }

    if (remain < frame_len) {
      // 剩余数据不足以构成完整帧，跳出循环等待后续字节
      break;
    }

    if (remote_process(&work_buf[pos], self->target)) {
      pos += frame_len; // 校验并解析成功，推进整帧
    } else {
      pos++; // 整帧 CRC16 校验失败，滑窗 1 字节重同步
    }
  }

  self->stash_len = total - pos; // 计算剩余未处理的数据长度
  if (self->stash_len > sizeof(self->stash)) {
    // 如果剩余数据超过缓存容量，调整起始位置以截取最新的数据
    pos = total - sizeof(self->stash);
    self->stash_len = sizeof(self->stash);
  }

  if (self->stash_len > 0U) {
    // 将未处理的数据保存到stash缓冲区，用于下次处理
    memcpy(self->stash, &work_buf[pos], self->stash_len);
  }
}

//! RX DMA 接收回调（中断上下文）：写入 FIFO 后通知任务解析。
static void Game_RxCallback(uint8_t *data, size_t size)
{
  if ((data == NULL) || (size == 0U) || (instance_ == NULL)) {
    return;
  }

  const uint32_t rx_err_count =
      STM32UART_GetRxErrorCount(&instance_->uart_receive_);
  if (rx_err_count != game_last_rx_error_count_) {
    game_last_rx_error_count_ = rx_err_count;
    /* 不在 ISR 修改消费者指针 rx_tail，改为通知任务侧统一清空半包与 FIFO。 */
    game_stash_reset_pending_ = true;
  }

  for (size_t i = 0U; i < size; ++i) {
    Game_PushRxByteFromISR(instance_, data[i]);
  }

  if (instance_->thread_alert != NULL) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xTaskNotifyFromISR(instance_->thread_alert, GAME_SIGNAL_RAW_READY, eSetBits,
                       &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  }
}

/**
 * @brief 初始化遥控器数据
 *
 * 此函数负责初始化自定义机器人数据结构，将其所有字段清零。
 */
void remote_control_data_init(void)
{
  taskENTER_CRITICAL();
  memset(&custom_robot_data, 0, sizeof(custom_robot_data));
  game_shoot_speed_valid_ = false;
  game_shoot_speed_mps_ = 0.0f;
  game_shoot_speed_tick_ms_ = 0U;
  game_rx_valid_ = false;
  game_last_rx_tick_ms_ = 0U;
  taskEXIT_CRITICAL();
}

bool Game_IsOnline(uint32_t now_ms, uint32_t timeout_ms)
{
  bool valid = false;
  uint32_t last_tick = 0U;
  taskENTER_CRITICAL();
  valid = game_rx_valid_;
  last_tick = game_last_rx_tick_ms_;
  taskEXIT_CRITICAL();
  return valid && time_within_ms(now_ms, last_tick, timeout_ms);
}

bool Game_GetBulletSpeed(float *speed_out, uint32_t *last_rx_ms_out)
{
  if (speed_out == NULL) {
    return false;
  }
  bool valid = false;
  float speed = 0.0f;
  uint32_t tick = 0U;
  taskENTER_CRITICAL();
  valid = game_shoot_speed_valid_;
  speed = game_shoot_speed_mps_;
  tick = game_shoot_speed_tick_ms_;
  taskEXIT_CRITICAL();

  *speed_out = valid ? speed : 0.0f;
  if (last_rx_ms_out != NULL) {
    *last_rx_ms_out = tick;
  }
  return valid;
}

bool remote_process(uint8_t *data, CommuniCateTypeDef *out_data)
{
  // 检查输入参数是否有效
  if ((data == NULL) || (out_data == NULL)) {
    return false;
  }

  // 检查帧头是否匹配预期值
  if (data[SOF] != JUDGE_System_FH) {
    return false;
  }

  // 从数据帧中提取数据长度信息
  uint16_t data_len =
      (uint16_t)(data[DATA_LENGTH] | ((uint16_t)data[DATA_LENGTH + 1U] << 8U));
  // 计算整个帧的长度
  size_t frame_len = Game_GetFrameLen(data);

  // 验证帧长度是否在允许的范围内
  if ((frame_len < GAME_MIN_FRAME_LEN) || (frame_len > GAME_MAX_FRAME_LEN)) {
    return false;
  }

  // 验证帧头的CRC8校验
  if (Verify_CRC8_Check_Sum(data, Frame_header_LEN) != TRUE) {
    return false;
  }
  // 验证整个帧的CRC16校验
  if (Verify_CRC16_Check_Sum(data, (uint32_t)frame_len) != TRUE) {
    return false;
  }

  /* 任一合法裁判系统帧即刷新链路活跃时间戳，供断连后清零旧弹速使用。 */
  {
    const uint32_t rx_tick = HAL_GetTick();
    taskENTER_CRITICAL();
    game_last_rx_tick_ms_ = rx_tick;
    game_rx_valid_ = true;
    taskEXIT_CRITICAL();
  }

  // 提取命令ID
  uint16_t com =
      (uint16_t)(data[RM_CMD_ID] | ((uint16_t)data[RM_CMD_ID + 1U] << 8U));
  // 指向有效载荷数据的指针
  uint8_t *payload = data + RM_DATA;
  // 指向裁判系统数据的指针
  data_t *judge_data = &out_data->judge_data;

#define COPY_PAYLOAD(field)                                                    \
  do {                                                                         \
    if (data_len >= (uint16_t)sizeof(field)) {                                 \
      taskENTER_CRITICAL();                                                    \
      memcpy(&(field), payload, sizeof(field));                                \
      taskEXIT_CRITICAL();                                                     \
    }                                                                          \
  } while (0)

  // 根据命令ID处理不同类型的数据
  switch (com) {
  case GAME_STATE_ID:
    COPY_PAYLOAD(judge_data->game_status);
    break;
  case GAME_RESULT_ID:
    COPY_PAYLOAD(judge_data->game_result);
    break;
  case GAME_ROBOT_ID:
    COPY_PAYLOAD(judge_data->game_robot_hp);
    break;
  case EVENT_DATA_ID:
    COPY_PAYLOAD(judge_data->event_data);
    break;
  case JUDGE_WARN_ID:
    COPY_PAYLOAD(judge_data->referee_warning);
    break;
  case DART_INFO_ID:
    COPY_PAYLOAD(judge_data->dart_info);
    break;
  case ROBOT_STATUS_ID:
    COPY_PAYLOAD(judge_data->robot_status);
    break;
  case POWER_HEAR_ID:
    COPY_PAYLOAD(judge_data->power_heat_data);
    break;
  case ROBOT_POS_ID:
    COPY_PAYLOAD(judge_data->robot_pos);
    break;
  case BUFF_ID:
    COPY_PAYLOAD(judge_data->buff);
    break;
  case HURT_ID:
    COPY_PAYLOAD(judge_data->hurt_data);
    break;
  case SHOOT_ID:
    if (data_len >= (uint16_t)sizeof(judge_data->shoot_data)) {
      struct shoot_data_t shoot_tmp;
      memcpy(&shoot_tmp, payload, sizeof(shoot_tmp));
      float speed = 0.0f;
      memcpy(&speed, &shoot_tmp.initial_speed, sizeof(speed));
      const uint32_t now_ms = HAL_GetTick();
      taskENTER_CRITICAL();
      judge_data->shoot_data = shoot_tmp;
      if (isfinite(speed) && (speed > 0.0f) && (speed < 100.0f)) {
        game_shoot_speed_mps_ = speed;
        game_shoot_speed_tick_ms_ = now_ms;
        game_shoot_speed_valid_ = true;
      }
      taskEXIT_CRITICAL();
    }
    break;
  case SHOOT_ALLOW_ID:
    COPY_PAYLOAD(judge_data->projectile_allowance);
    break;
  case RFID_STATUS_ID:
    COPY_PAYLOAD(judge_data->rfid_status);
    break;
  case DART_CLIENT_CMD_ID:
    COPY_PAYLOAD(judge_data->dart_client_cmd);
    break;
  case GROUND_ROBOT_POS_ID:
    COPY_PAYLOAD(judge_data->ground_robot_position);
    break;
  case RADAR_MARK_DATA_ID:
    COPY_PAYLOAD(judge_data->radar_mark_data);
    break;
  case SENTRY_INFO_ID:
    COPY_PAYLOAD(judge_data->sentry_info);
    break;
  case RADAR_INFO_ID:
    COPY_PAYLOAD(judge_data->radar_info);
    break;
  case ROBOT_INTERACTION_ID:
    /* 0x0301 为变长包：6 字节头 + 0..112 字节 user_data，清零尾部后按实际长度拷贝。 */
    if ((data_len >= 6U) &&
        (data_len <= (uint16_t)sizeof(out_data->robot_interaction_data))) {
      taskENTER_CRITICAL();
      memset(&out_data->robot_interaction_data, 0,
             sizeof(out_data->robot_interaction_data));
      memcpy(&out_data->robot_interaction_data, payload, data_len);
      taskEXIT_CRITICAL();
    }
    break;
  case CUSTOM_CONTROLLER_ID:
    COPY_PAYLOAD(out_data->custom_robot_data);
    break;
  case map_find:
    COPY_PAYLOAD(out_data->map_command);
    break;
  case remote_control_ID:
    COPY_PAYLOAD(out_data->remote_control_data);
    break;
  default:
    break;
  }

#undef COPY_PAYLOAD
  return true;
}

//! 初始化 game 对象，绑定 UART RX DMA 和解析目标。
err_t Game_Init(Game_t *self, UART_HandleTypeDef *uart_handle,
                CommuniCateTypeDef *target)
{
  if ((self == NULL) || (target == NULL)) {
    if (self != NULL) {
      self->init_error_ = PTR_NULL;
    }
    return PTR_NULL;
  }

  memset(self, 0, sizeof(*self));
  game_last_rx_error_count_ = 0U;
  game_stash_reset_pending_ = false;
  self->target = target;
  self->init_error_ = STM32UART_Init(
      &self->uart_receive_, uart_handle,
      (BSP_UART_RawData_t){game_rx_dma_buff_, sizeof(game_rx_dma_buff_)},
      Game_RxCallback);
  instance_ = self;

  return self->init_error_;
}

//! 启动 UART 循环 DMA 接收。
err_t Game_Start(Game_t *self)
{
  if (self == NULL) {
    return PTR_NULL;
  }
  if (self->init_error_ != OK) {
    return self->init_error_;
  }

  self->rx_head = 0U;
  self->rx_tail = 0U;
  self->rx_fifo_overflowed = false;
  self->rx_fifo_overflow_count = 0U;
  game_last_rx_error_count_ = STM32UART_GetRxErrorCount(&self->uart_receive_);
  game_stash_reset_pending_ = false;
  Game_ResetStash(self);

  return STM32UART_SetRxDMA(&self->uart_receive_);
}

//! 任务周期入口：等待 RX 通知，处理 FIFO 和裁判系统帧解析。
void Game_Update(Game_t *self, uint32_t timeout_ms)
{
  if (self == NULL) {
    return;
  }

  xTaskNotifyWait(0U, GAME_SIGNAL_RAW_READY, NULL, pdMS_TO_TICKS(timeout_ms));

  taskENTER_CRITICAL();
  const bool reset_stash = game_stash_reset_pending_;
  game_stash_reset_pending_ = false;
  taskEXIT_CRITICAL();
  if (reset_stash) {
    /* 仅丢弃误码前的残留半包 stash，保留误码恢复后刚刚入队的新有效字节。 */
    Game_ResetStash(self);
  }

  if (Game_ConsumeRxOverflow(self)) {
    Game_ClearRxFifo(self);
    Game_ResetStash(self);
  }

  uint8_t local_buf[GAME_RX_BATCH_LEN];
  uint16_t count = 0U;
  while (Game_PopRxBatch(self, local_buf, (uint16_t)sizeof(local_buf),
                         &count)) {
    Game_FeedBytes(self, local_buf, count);
  }

  if (Game_ConsumeRxOverflow(self)) {
    Game_ClearRxFifo(self);
    Game_ResetStash(self);
  }

  /* 若 ISR 恢复因突发限流延后，则在任务上下文兜底重启接收。 */
  if (STM32UART_GetLastError(&self->uart_receive_) != OK) {
    taskENTER_CRITICAL();
    self->rx_tail = self->rx_head;
    self->rx_fifo_overflowed = false;
    game_stash_reset_pending_ = false;
    game_last_rx_error_count_ = STM32UART_GetRxErrorCount(&self->uart_receive_);
    taskEXIT_CRITICAL();
    Game_ResetStash(self);
    (void)STM32UART_RestartRxDMA(&self->uart_receive_);
  }
}
