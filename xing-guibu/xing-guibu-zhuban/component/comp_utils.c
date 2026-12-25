/*
  自定义的小工具
*/

#include "comp_utils.h"

#include <math.h>
#include <string.h>

#include "SEGGER_RTT.h"
#include "bsp_log.h"
#include "main.h"

/**
 * @brief 计算平方根倒数
 *
 * @param x 输入
 * @return float 计算结果；非正或非有限输入返回 0
 */
float inv_sqrtf(float x) {
  if (!isfinite(x) || (x <= 0.0f)) {
    return 0.0f;
  }
  return 1.0f / sqrtf(x);
}

/**
 * @brief 将值限制在 -limit 和 limit 之间。
 *
 * @param x 输入
 * @param limit 上下界的绝对值
 * @return float 操作后的值；非有限输入返回 0
 */
float abs_clampf(float x, float limit) {
  if (!isfinite(x) || !isfinite(limit)) {
    return 0.0f;
  }
  const float abs_limit = fabsf(limit);
  if (x > abs_limit) {
    return abs_limit;
  }
  if (x < -abs_limit) {
    return -abs_limit;
  }
  return x;
}

/**
 * @brief 将值限制在下限和上限之间。
 *
 * @param origin 被操作的值
 * @param lo 下限
 * @param hi 上限
 */
void clampf(float *origin, float lo, float hi) {
  ASSERT(origin != NULL);
  ASSERT(hi >= lo);
  if ((origin == NULL) || !isfinite(lo) || !isfinite(hi)) {
    return;
  }
  if (lo > hi) {
    const float tmp = lo;
    lo = hi;
    hi = tmp;
  }
  if (!isfinite(*origin)) {
    *origin = (lo <= 0.0f && hi >= 0.0f) ? 0.0f : lo;
    return;
  }
  if (*origin < lo) {
    *origin = lo;
  } else if (*origin > hi) {
    *origin = hi;
  }
}

/**
 * @brief 符号函数
 *
 * @param x 输入
 * @return float 正数返回 1.0f，负数返回 -1.0f，0 或非有限数返回 0.0f
 */
float signf(float x) {
  if (!isfinite(x) || (x == 0.0f)) {
    return 0.0f;
  }
  return (x > 0.0f) ? 1.0f : -1.0f;
}

/**
 * @brief 计算循环值的最短误差，归约到 [-range/2, range/2]
 *
 * @param sp 设定值
 * @param fb 反馈值
 * @param range 周期范围，正数时起效
 * @return float 最短有符号误差
 */
float circle_error(float sp, float fb, float range) {
  if (!isfinite(sp) || !isfinite(fb)) {
    return 0.0f;
  }
  float error = sp - fb;
  if (isfinite(range) && (range > 0.0f)) {
    /* 先取余，支持超过一圈的任意多圈目标差值。 */
    error = fmodf(error, range);
    const float half_range = range * 0.5f;
    if (error > half_range) {
      error -= range;
    } else if (error < -half_range) {
      error += range;
    }
  }
  return error;
}

/**
 * @brief 循环加法，将结果归约到 [0, range)
 *
 * @param origin 被操作的值
 * @param delta 变化量
 * @param range 周期范围，正数时起效
 */
void circle_add(float *origin, float delta, float range) {
  if ((origin == NULL) || !isfinite(*origin) || !isfinite(delta)) {
    return;
  }
  float out = *origin + delta;
  if (!isfinite(out)) {
    return;
  }
  if (isfinite(range) && (range > 0.0f)) {
    out = fmodf(out, range);
    if (out < 0.0f) {
      out += range;
    }
    if (out >= range) {
      out = 0.0f;
    }
  }
  *origin = out;
}

/**
 * @brief 循环值取反并归一化到 [0, 2*PI)
 *
 * @param origin 被操作的值
 */
void circle_reverse(float *origin) {
  if ((origin == NULL) || !isfinite(*origin)) {
    return;
  }
  float val = -(*origin);
  circle_add(&val, 0.0f, M_2PI);
  *origin = val;
}

/**
 * @brief 断言失败处理：输出位置后关中断停机，防止其余任务或电机继续失控运行
 *
 * @param file 文件名
 * @param line 行号
 */
void verify_failed(const char *file, uint32_t line) {
#if BSP_LOG_ENABLED
  const char *safe_file = (file != NULL) ? file : "(null)";
  if (LOG_ERROR("verify", "verify_failed at %s:%u", safe_file,
                (unsigned)line) != OK) {
    /* 若断言触发于 ISR、临界区或 BSPLogInit() 之前，LOG_ERROR 会被上下文检查拒绝，
     * 停机前直接通过 RTT 输出，避免丢失断言位置。 */
    SEGGER_RTT_printf(BSP_LOG_CHANNEL_TERMINAL,
                      "[ERROR][verify] verify_failed at %s:%u\r\n", safe_file,
                      (unsigned)line);
  }
#else
  RM_UNUSED(file);
  RM_UNUSED(line);
#endif
  __disable_irq();
  for (;;) {
  }
}
