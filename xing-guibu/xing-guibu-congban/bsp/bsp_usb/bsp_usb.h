#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "comp_cmd.h"
#include "main.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"

// ==================== USB CDC 类型与回调定义 ====================

//! USB BSP 逻辑设备编号（STM32H723 使用 USB_OTG_HS 内置 FS PHY）。
typedef enum {
  BSP_USB_HS = 0,

  BSP_USB_NUMBER,
  BSP_USB_ID_ERROR
} BSP_USB_t;

//! 用户接收回调（在 OTG_HS_IRQHandler 中断上下文调用，请勿做耗时操作）。
typedef void (*STM32USB_RxCallback_t)(uint8_t* data, size_t size);

//! 用户发送完成回调（CDC IN 传输完成后在中断上下文调用）。
typedef void (*STM32USB_TxCompleteCallback_t)(void);

//! USB CDC BSP 控制块。
typedef struct {
  BSP_USB_t id_;                               //! BSP 逻辑 USB 设备编号
  USBD_HandleTypeDef* usb_handle_;             //! USBD 设备句柄（&hUsbDeviceHS）
  STM32USB_RxCallback_t rx_callback_;          //! CDC OUT 数据回调
  STM32USB_TxCompleteCallback_t tx_callback_;  //! CDC IN 完成回调
  volatile uint32_t tx_start_tick_;            //! 最近一次启动 IN 传输的时间戳（ms）
  volatile err_t last_error_;                  //! 最近一次 BSP 操作结果
} STM32USB_t;

#ifdef __cplusplus
extern "C" {
#endif

// ==================== USB CDC 公开接口 ====================

//! 将 USBD 句柄映射到 BSP USB 逻辑 ID。
BSP_USB_t BSP_USB_get_id(USBD_HandleTypeDef* usb_handle);

//! 初始化 USB CDC BSP 控制块，绑定 hUsbDeviceHS 与收发回调。
err_t STM32USB_Init(STM32USB_t* self, USBD_HandleTypeDef* usb_handle,
                    STM32USB_RxCallback_t rx_callback,
                    STM32USB_TxCompleteCallback_t tx_callback);

//! 通过 USB CDC 发送一段数据（拷贝到 UserTxBufferHS 后启动 IN 传输）。
//! 未枚举返回 STATE_ERR，发送通道忙返回 BUSY。
err_t STM32USB_Write(STM32USB_t* self, const uint8_t* data, size_t size);

//! 更新 USB CDC RX 用户回调。
void STM32USB_SetRxCallback(STM32USB_t* self, STM32USB_RxCallback_t callback);

//! 更新 USB CDC TX 完成回调。
void STM32USB_SetTxCompleteCallback(STM32USB_t* self,
                                    STM32USB_TxCompleteCallback_t callback);

//! 检查 USB 设备是否已枚举进入 CONFIGURED 状态。
bool STM32USB_IsConfigured(const STM32USB_t* self);

//! 检查主机串口端是否已就绪（DTR 拉高并度过 open->tcsetattr 回显窗口，或已收到主机下行数据）。
bool STM32USB_IsHostReady(const STM32USB_t* self);

//! 读取最近一次错误码。
err_t STM32USB_GetLastError(const STM32USB_t* self);

//! 处理 CDC 控制线状态变化（DTR 开关，由 usbd_cdc_if.c 的 CDC_Control_HS/Init/DeInit 调用）。
void STM32USB_HandleLineState(USBD_HandleTypeDef* usb_handle, bool dtr_active);

//! 处理 CDC OUT 收到的数据（由 usbd_cdc_if.c 的 CDC_Receive_HS 调用）。
void STM32USB_HandleRxData(USBD_HandleTypeDef* usb_handle, uint8_t* data,
                           size_t size);

//! 处理 CDC IN 发送完成事件（由 usbd_cdc_if.c 的 CDC_TransmitCplt_HS 调用）。
void STM32USB_HandleTxComplete(USBD_HandleTypeDef* usb_handle);

#ifdef __cplusplus
}
#endif
