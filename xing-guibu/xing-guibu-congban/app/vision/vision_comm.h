/**
 * @file vision_comm.h
 * @brief 视觉通信接口占位；硬件通道确定后再绑定 UART 或 USB CDC。
 */
#pragma once

#include "comp_cmd.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

err_t vision_comm_init(void);
bool vision_comm_is_ready(void);
err_t vision_comm_send(const uint8_t *data, size_t size);

#ifdef __cplusplus
}
#endif
