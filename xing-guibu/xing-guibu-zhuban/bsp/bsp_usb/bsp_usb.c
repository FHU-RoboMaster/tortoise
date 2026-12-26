#include "bsp_usb.h"

#include <string.h>

#include "FreeRTOS.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "task.h"

/* 主机打开 /dev/ttyACM* 拉高 DTR 后短暂等待 20ms 再发数，避开 stty 探测与 Linux open()->tcsetattr(-echo) 瞬态回显窗口。 */
#define BSP_USB_DTR_SETTLE_MS (20U)
/* USB CDC IN 传输超时阈值：若主机崩溃或停止读取导致 TxState 长期挂死，超时后自动 flush 端点恢复。 */
#define BSP_USB_TX_TIMEOUT_MS (20U)

extern USBD_HandleTypeDef hUsbDeviceHS;
extern uint8_t UserTxBufferHS[APP_TX_DATA_SIZE];

static STM32USB_t* stm32_usb_map[BSP_USB_NUMBER] = {0};
/* 独立于 STM32USB_t 实例记录 DTR/RX 就绪状态，确保 MX_USB_DEVICE_Init 早于 vision_task 枚举时不错过 DTR 事件。 */
static volatile bool stm32_usb_dtr_active[BSP_USB_NUMBER] = {0};
static volatile uint32_t stm32_usb_dtr_tick[BSP_USB_NUMBER] = {0};
static volatile bool stm32_usb_rx_seen[BSP_USB_NUMBER] = {0};

BSP_USB_t BSP_USB_get_id(USBD_HandleTypeDef* usb_handle)
{
  if (usb_handle == &hUsbDeviceHS) {
    return BSP_USB_HS;
  }
  return BSP_USB_ID_ERROR;
}

static bool BSP_USB_is_valid_id(BSP_USB_t id)
{
  return (id != BSP_USB_ID_ERROR) && (id < BSP_USB_NUMBER);
}

static STM32USB_t* BSP_USB_get_object(USBD_HandleTypeDef* usb_handle)
{
  const BSP_USB_t id = BSP_USB_get_id(usb_handle);
  if (!BSP_USB_is_valid_id(id)) {
    return NULL;
  }
  return stm32_usb_map[id];
}

static err_t BSP_USB_status_to_error(uint8_t status)
{
  if (status == USBD_OK) {
    return OK;
  }
  if (status == USBD_BUSY) {
    return BUSY;
  }
  if (status == USBD_EMEM) {
    return NO_MEM;
  }
  return FAILED;
}

err_t STM32USB_Init(STM32USB_t* self, USBD_HandleTypeDef* usb_handle,
                    STM32USB_RxCallback_t rx_callback,
                    STM32USB_TxCompleteCallback_t tx_callback)
{
  if (self == NULL) {
    LOG_ERROR("USB", "初始化失败：对象为空");
    return PTR_NULL;
  }

  self->id_ =
      (usb_handle != NULL) ? BSP_USB_get_id(usb_handle) : BSP_USB_ID_ERROR;
  self->usb_handle_ = usb_handle;
  self->rx_callback_ = rx_callback;
  self->tx_callback_ = tx_callback;
  self->tx_start_tick_ = 0U;
  self->last_error_ = PENDING;

  if (self->usb_handle_ == NULL) {
    self->last_error_ = PTR_NULL;
    LOG_ERROR("USB", "初始化失败：设备句柄为空");
    return self->last_error_;
  }

  if (!BSP_USB_is_valid_id(self->id_)) {
    self->last_error_ = NOT_FOUND;
    LOG_ERROR("USB", "初始化失败：不支持的USB设备句柄");
    return self->last_error_;
  }

  if ((stm32_usb_map[self->id_] != NULL) &&
      (stm32_usb_map[self->id_] != self)) {
    self->last_error_ = BUSY;
    LOG_ERROR("USB", "初始化失败：USB设备已被其他对象注册");
    return self->last_error_;
  }

  stm32_usb_map[self->id_] = self;
  self->last_error_ = OK;
  LOG_DEBUG("USB", "H7 USB CDC (HS/FS PHY) 对象初始化完成");
  return self->last_error_;
}

bool STM32USB_IsConfigured(const STM32USB_t* self)
{
  if ((self == NULL) || (self->usb_handle_ == NULL)) {
    return false;
  }
  return (self->usb_handle_->dev_state == USBD_STATE_CONFIGURED) &&
         (self->usb_handle_->pClassData != NULL);
}

bool STM32USB_IsHostReady(const STM32USB_t* self)
{
  if (!STM32USB_IsConfigured(self) || !BSP_USB_is_valid_id(self->id_)) {
    return false;
  }

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const bool rx_seen = stm32_usb_rx_seen[self->id_];
  const bool dtr_active = stm32_usb_dtr_active[self->id_];
  const uint32_t dtr_tick = stm32_usb_dtr_tick[self->id_];
  __set_PRIMASK(primask);

  if (rx_seen) {
    return true;
  }
  if (!dtr_active) {
    return false;
  }
  return time_after_ms(HAL_GetTick(), dtr_tick, BSP_USB_DTR_SETTLE_MS - 1U);
}

err_t STM32USB_Write(STM32USB_t* self, const uint8_t* data, size_t size)
{
  if ((self == NULL) || (data == NULL) || (self->usb_handle_ == NULL)) {
    return PTR_NULL;
  }
  if (__get_IPSR() != 0U) {
    self->last_error_ = NOT_SUPPORT;
    return NOT_SUPPORT;
  }
  if (size == 0U) {
    self->last_error_ = SIZE_ERR;
    return self->last_error_;
  }
  if (size > APP_TX_DATA_SIZE) {
    self->last_error_ = OUT_OF_RANGE;
    return self->last_error_;
  }

  err_t result = OK;
  const uint32_t now_ms = HAL_GetTick();
  taskENTER_CRITICAL();
  if (!STM32USB_IsConfigured(self)) {
    result = STATE_ERR;
  } else {
    USBD_CDC_HandleTypeDef* cdc =
        (USBD_CDC_HandleTypeDef*)self->usb_handle_->pClassData;
    if (cdc == NULL) {
      result = STATE_ERR;
    } else if (cdc->TxState != 0U) {
      if (time_after_ms(now_ms, self->tx_start_tick_, BSP_USB_TX_TIMEOUT_MS)) {
        /* 主机端未及时取走上一包 IN 数据：先 Abort 禁用活跃 IN 端点再 Flush TxFIFO，
         * 符合 STM32H7 OTG_HS RM0468 时序要求，再回收 TxState 恢复发送。 */
        if (self->usb_handle_->pData != NULL) {
          (void)HAL_PCD_EP_Abort((PCD_HandleTypeDef*)self->usb_handle_->pData,
                                 CDC_IN_EP);
        }
        (void)USBD_LL_FlushEP(self->usb_handle_, CDC_IN_EP);
        cdc->TxState = 0U;
      } else {
        result = BUSY;
      }
    }

    if (result == OK) {
      memcpy(UserTxBufferHS, data, size);

      uint8_t status = USBD_CDC_SetTxBuffer(self->usb_handle_, UserTxBufferHS,
                                            (uint16_t)size);
      if (status != USBD_OK) {
        result = BSP_USB_status_to_error(status);
      } else {
        self->tx_start_tick_ = HAL_GetTick();
        status = USBD_CDC_TransmitPacket(self->usb_handle_);
        result = BSP_USB_status_to_error(status);
      }
    }
  }
  self->last_error_ = result;
  taskEXIT_CRITICAL();
  return result;
}

void STM32USB_SetRxCallback(STM32USB_t* self, STM32USB_RxCallback_t callback)
{
  if (self != NULL) {
    self->rx_callback_ = callback;
  }
}

void STM32USB_SetTxCompleteCallback(STM32USB_t* self,
                                    STM32USB_TxCompleteCallback_t callback)
{
  if (self != NULL) {
    self->tx_callback_ = callback;
  }
}

err_t STM32USB_GetLastError(const STM32USB_t* self)
{
  if (self == NULL) {
    return PTR_NULL;
  }
  return self->last_error_;
}

void STM32USB_HandleLineState(USBD_HandleTypeDef* usb_handle, bool dtr_active)
{
  const BSP_USB_t id = BSP_USB_get_id(usb_handle);
  if (!BSP_USB_is_valid_id(id)) {
    return;
  }

  if (dtr_active) {
    if (!stm32_usb_dtr_active[id]) {
      stm32_usb_dtr_tick[id] = HAL_GetTick();
    }
    stm32_usb_dtr_active[id] = true;
  } else {
    stm32_usb_dtr_active[id] = false;
    stm32_usb_rx_seen[id] = false;
  }
}

void STM32USB_HandleRxData(USBD_HandleTypeDef* usb_handle, uint8_t* data,
                           size_t size)
{
  const BSP_USB_t id = BSP_USB_get_id(usb_handle);
  if (BSP_USB_is_valid_id(id) && (data != NULL) && (size > 0U)) {
    /* 兼容极少数不拉高 DTR 的串口工具：一旦收到主机下行字节即认为主机已打开串口。 */
    stm32_usb_rx_seen[id] = true;
  }

  STM32USB_t* usb = BSP_USB_get_object(usb_handle);
  if ((usb == NULL) || (data == NULL) || (size == 0U) ||
      (usb->rx_callback_ == NULL)) {
    return;
  }

  usb->last_error_ = OK;
  usb->rx_callback_(data, size);
}

void STM32USB_HandleTxComplete(USBD_HandleTypeDef* usb_handle)
{
  STM32USB_t* usb = BSP_USB_get_object(usb_handle);
  if (usb == NULL) {
    return;
  }

  usb->last_error_ = OK;
  if (usb->tx_callback_ != NULL) {
    usb->tx_callback_();
  }
}
