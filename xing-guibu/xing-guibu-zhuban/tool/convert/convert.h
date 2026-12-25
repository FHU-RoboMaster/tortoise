#pragma once

#include <math.h>
#include <stdint.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define CONVERT_PI_F 3.14159265358979323846f
#define jie_MI 3.141592f
#define TWO_PI (2.0f * CONVERT_PI_F)
#define YAW_ALIGN_ANGLE 0

static inline float GetAngleBetween360(float angle) {
  if (!isfinite(angle)) {
    return 0.0f;
  }
  float out = fmodf(angle, 360.0f);
  if (out < 0.0f) {
    out += 360.0f;
  }
  return out;
}

static inline float GetAngleBetween180(float angle) {
  if (!isfinite(angle)) {
    return 0.0f;
  }
  float out = fmodf(angle, 360.0f);
  if (out > 180.0f) {
    out -= 360.0f;
  } else if (out < -180.0f) {
    out += 360.0f;
  }
  return out;
}

static inline float Limit_Radian(float angle) {
  if (!isfinite(angle)) {
    return 0.0f;
  }
  float out = fmodf(angle, TWO_PI);
  if (out > CONVERT_PI_F) {
    out -= TWO_PI;
  } else if (out < -CONVERT_PI_F) {
    out += TWO_PI;
  }
  return out;
}

#ifdef __cplusplus
extern "C" {
#endif

// 无符号整数转换函数（内部含范围钳位与非有限值保护）
int float_to_uint(float x_float, float x_min, float x_max, int bits);
float uint_to_float(int x_int, float x_min, float x_max, int bits);

#ifdef __cplusplus
}
#endif
