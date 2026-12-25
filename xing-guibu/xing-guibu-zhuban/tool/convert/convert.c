#include "convert.h"

#include <math.h>
#include <stdint.h>

/**
 * @brief 将浮点数线性映射到 [0, (1 << bits) - 1] 无符号整型，内部做有限值与边界钳位。
 */
int float_to_uint(float x_float, float x_min, float x_max, int bits) {
  if ((bits <= 0) || (bits > 30) || !isfinite(x_min) || !isfinite(x_max) ||
      (x_max <= x_min)) {
    return 0;
  }

  const int max_int = (1 << bits) - 1;
  if (!isfinite(x_float)) {
    return (x_min <= 0.0f && x_max >= 0.0f)
               ? (int)((0.0f - x_min) * (float)max_int / (x_max - x_min))
               : 0;
  }

  if (x_float <= x_min) {
    return 0;
  }
  if (x_float >= x_max) {
    return max_int;
  }

  const float span = x_max - x_min;
  const int val = (int)((x_float - x_min) * ((float)max_int) / span);
  if (val < 0) {
    return 0;
  }
  if (val > max_int) {
    return max_int;
  }
  return val;
}

/**
 * @brief 将 [0, (1 << bits) - 1] 无符号量化整数线性还原为 [x_min, x_max] 浮点数。
 */
float uint_to_float(int x_int, float x_min, float x_max, int bits) {
  if ((bits <= 0) || (bits > 30) || !isfinite(x_min) || !isfinite(x_max) ||
      (x_max <= x_min)) {
    return 0.0f;
  }

  const int max_int = (1 << bits) - 1;
  if (x_int < 0) {
    x_int = 0;
  } else if (x_int > max_int) {
    x_int = max_int;
  }

  const float span = x_max - x_min;
  return ((float)x_int) * span / ((float)max_int) + x_min;
}
