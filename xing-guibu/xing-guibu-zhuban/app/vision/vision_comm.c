/**
 * @file vision_comm.c
 * @brief 视觉通信占位实现。
 */
#include "vision_comm.h"

err_t vision_comm_init(void) {
  return OK;
}

bool vision_comm_is_ready(void) {
  return false;
}

err_t vision_comm_send(const uint8_t *data, size_t size) {
  (void)data;
  (void)size;
  return NOT_SUPPORT;
}
