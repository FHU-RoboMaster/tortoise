#include "bsp_dwt.h"

#include <math.h>
#include <stddef.h>

#include "cmsis_os.h"

// ==================== DWT 时间基准状态 ====================

//! 当前拆分后的系统时间，单位为秒/毫秒/微秒。
static DWT_Time_t SysTime;
//! CPU 主频及常用毫秒、微秒换算因子。
static uint32_t CPU_FREQ_Hz, CPU_FREQ_Hz_ms, CPU_FREQ_Hz_us;
//! CYCCNT 32 位计数器溢出次数。
static volatile uint32_t CYCCNT_RountCount;
//! 上一次读取到的 CYCCNT 值，用于判断是否发生回绕。
static volatile uint32_t CYCCNT_LAST;
//! 64 位软件扩展计数器，结合溢出次数计算总周期数。
static volatile uint64_t CYCCNT64;

static inline uint32_t DWT_EnterCritical(void) {
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  return primask;
}

static inline void DWT_ExitCritical(uint32_t primask) {
  __set_PRIMASK(primask);
}

// ==================== 原子 64 位周期计数维护 ====================

/**
 * @brief 原子读取并更新 64 位扩展周期计数（单次采样 CYCCNT，杜绝回绕漏计/跳变与多任务撕裂）。
 */
static uint64_t DWT_GetTotalCycles64(void) {
  const uint32_t primask = DWT_EnterCritical();
  const uint32_t cnt_now = DWT->CYCCNT;
  if (cnt_now < CYCCNT_LAST) {
    CYCCNT_RountCount++;
  }
  CYCCNT_LAST = cnt_now;
  const uint64_t total =
      (((uint64_t)CYCCNT_RountCount) << 32) | (uint64_t)cnt_now;
  CYCCNT64 = total;
  DWT_ExitCritical(primask);
  return total;
}

// ==================== 初始化与时间差接口 ====================

//! 初始化 DWT CYCCNT 计数器，并保存 CPU 主频换算因子。
void DWT_Init(uint32_t CPU_Freq_mHz) {
  if (CPU_Freq_mHz == 0U) {
    CPU_Freq_mHz = HAL_RCC_GetSysClockFreq() / 1000000U;
  }
  if (CPU_Freq_mHz == 0U) {
    CPU_Freq_mHz = 1U;
  }

  const uint32_t primask = DWT_EnterCritical();
  //! 使能 DWT/ITM 调试跟踪外设访问。
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

  //! 清零并启动 Cortex-M DWT CYCCNT 周期计数器。
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  CPU_FREQ_Hz = CPU_Freq_mHz * 1000000U;
  CPU_FREQ_Hz_ms = CPU_FREQ_Hz / 1000U;
  CPU_FREQ_Hz_us = CPU_FREQ_Hz / 1000000U;
  CYCCNT_RountCount = 0U;
  CYCCNT_LAST = 0U;
  CYCCNT64 = 0ULL;
  SysTime.s = 0U;
  SysTime.ms = 0U;
  SysTime.us = 0U;
  DWT_ExitCritical(primask);

  (void)DWT_GetTotalCycles64();
}

//! 获取两次调用之间的秒级时间差，并更新调用方保存的上次计数值。
float DWT_GetDeltaT(uint32_t* cnt_last) {
  if ((cnt_last == NULL) || (CPU_FREQ_Hz == 0U)) {
    return 0.0f;
  }

  const uint64_t total = DWT_GetTotalCycles64();
  const uint32_t cnt_now = (uint32_t)total;
  const float dt = ((float)(uint32_t)(cnt_now - *cnt_last)) / (float)CPU_FREQ_Hz;
  *cnt_last = cnt_now;
  return dt;
}

//! 获取两次调用之间的秒级时间差，使用 double 提升返回精度。
double DWT_GetDeltaT64(uint32_t* cnt_last) {
  if ((cnt_last == NULL) || (CPU_FREQ_Hz == 0U)) {
    return 0.0;
  }

  const uint64_t total = DWT_GetTotalCycles64();
  const uint32_t cnt_now = (uint32_t)total;
  const double dt =
      ((double)(uint32_t)(cnt_now - *cnt_last)) / (double)CPU_FREQ_Hz;
  *cnt_last = cnt_now;
  return dt;
}

// ==================== 时间轴读取接口 ====================

//! 刷新软件时间轴，把 CYCCNT64 拆分为秒、毫秒和微秒字段。
void DWT_SysTimeUpdate(void) {
  if ((CPU_FREQ_Hz == 0U) || (CPU_FREQ_Hz_ms == 0U) || (CPU_FREQ_Hz_us == 0U)) {
    return;
  }

  const uint64_t cycles = DWT_GetTotalCycles64();
  const uint64_t sec = cycles / (uint64_t)CPU_FREQ_Hz;
  const uint64_t rem_after_s = cycles - sec * (uint64_t)CPU_FREQ_Hz;
  const uint16_t ms = (uint16_t)(rem_after_s / (uint64_t)CPU_FREQ_Hz_ms);
  const uint64_t rem_after_ms =
      rem_after_s - (uint64_t)ms * (uint64_t)CPU_FREQ_Hz_ms;
  const uint16_t us = (uint16_t)(rem_after_ms / (uint64_t)CPU_FREQ_Hz_us);

  const uint32_t primask = DWT_EnterCritical();
  SysTime.s = (uint32_t)sec;
  SysTime.ms = ms;
  SysTime.us = us;
  DWT_ExitCritical(primask);
}

//! 获取初始化以来的秒级时间轴（线程安全，基于局部 64 位周期快照）。
float DWT_GetTimeline_s(void) {
  if (CPU_FREQ_Hz == 0U) {
    return 0.0f;
  }
  const uint64_t cycles = DWT_GetTotalCycles64();
  return (float)((double)cycles / (double)CPU_FREQ_Hz);
}

//! 获取初始化以来的毫秒级时间轴（线程安全，基于局部 64 位周期快照）。
float DWT_GetTimeline_ms(void) {
  if (CPU_FREQ_Hz_ms == 0U) {
    return 0.0f;
  }
  const uint64_t cycles = DWT_GetTotalCycles64();
  return (float)((double)cycles / (double)CPU_FREQ_Hz_ms);
}

//! 获取初始化以来的微秒级时间轴（纯 64 位计算，无 71.5 分钟 32 位溢出问题）。
uint64_t DWT_GetTimeline_us(void) {
  if (CPU_FREQ_Hz_us == 0U) {
    return 0ULL;
  }
  const uint64_t cycles = DWT_GetTotalCycles64();
  return cycles / (uint64_t)CPU_FREQ_Hz_us;
}

// ==================== 忙等待延时 ====================

//! 使用 64 位扩展 CYCCNT 做秒级忙等待延时，支持超 8.26 秒且不受 SysTick 影响。
void DWT_Delay(float Delay) {
  if (!isfinite(Delay) || (Delay <= 0.0f) || (CPU_FREQ_Hz == 0U)) {
    return;
  }
  const uint64_t start = DWT_GetTotalCycles64();
  const uint64_t wait_cycles = (uint64_t)((double)Delay * (double)CPU_FREQ_Hz);
  while ((DWT_GetTotalCycles64() - start) < wait_cycles) {
  }
}
