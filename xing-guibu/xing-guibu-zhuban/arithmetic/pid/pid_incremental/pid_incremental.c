/**
 * @file pid_incremental.c
 * @brief 增量式 PID 控制器实现（修复变速积分、微分先行二阶差分与 dt 除零保护）
 */

#include "pid_incremental.h"

#include <math.h>

#include "bsp_dwt.h"

#define USE_TIME
#define PID_INC_DT_MIN_S (1.0e-5f)
#define PID_INC_DT_MAX_S (0.1f)

static void f_Trapezoid_Intergral_jie(PIDInstance_jie* pid) {
#ifdef USE_TIME
  pid->Iout = pid->Ki * ((pid->Err + pid->Last_Err) * 0.5f) * pid->dt;
#else
  pid->Iout = pid->Ki * ((pid->Err + pid->Last_Err) * 0.5f);
#endif
}

static void f_Changing_Integration_Rate_jie(PIDInstance_jie* pid) {
  const float abs_err = fabsf(pid->Err);

  if (abs_err <= pid->CoefB) {
    /* 小误差区间保持全额积分作用 */
    return;
  }
  if ((pid->CoefA > 0.0f) && (abs_err <= (pid->CoefA + pid->CoefB))) {
    const float factor = (pid->CoefA - abs_err + pid->CoefB) / pid->CoefA;
    pid->Iout *= factor;
  } else {
    pid->Iout = 0.0f;
  }
}

static void f_Integral_Limit_jie(PIDInstance_jie* pid) {
  if (pid->Iout > pid->IntegralLimit) {
    pid->Iout = pid->IntegralLimit;
  } else if (pid->Iout < -pid->IntegralLimit) {
    pid->Iout = -pid->IntegralLimit;
  }
}

static float f_Derivative_On_Measurement_jie(const PIDInstance_jie* pid) {
  if (pid->Kd == 0.0f) {
    return 0.0f;
  }
  /* 增量式微分先行：对测量值取二阶差分 ΔD = -Kd*(y(k) - 2*y(k-1) + y(k-2))/dt */
  const float d2y =
      pid->actual - 2.0f * pid->Last_actual + pid->Last_actual_pre;
#ifdef USE_TIME
  return -pid->Kd * d2y / pid->dt;
#else
  return -pid->Kd * d2y;
#endif
}

static void f_Derivative_Filter_jie(PIDInstance_jie* pid, float raw_dout) {
  const float rc = (pid->Derivative_LPF_RC > 0.0f) ? pid->Derivative_LPF_RC : 0.0f;
#ifdef USE_TIME
  const float denom = rc + pid->dt;
  const float factor = (denom > 0.0f) ? (pid->dt / denom) : 1.0f;
#else
  const float factor = 1.0f / (rc + 1.0f);
#endif
  pid->Dout = raw_dout * factor + pid->Last_Dout * (1.0f - factor);
  pid->Last_Dout = pid->Dout;
}

static void f_Output_Filter_jie(PIDInstance_jie* pid, float raw_output) {
  const float rc = (pid->Output_LPF_RC > 0.0f) ? pid->Output_LPF_RC : 0.0f;
#ifdef USE_TIME
  const float denom = rc + pid->dt;
  const float factor = (denom > 0.0f) ? (pid->dt / denom) : 1.0f;
#else
  const float factor = 1.0f / (rc + 1.0f);
#endif
  pid->Output = raw_output * factor + pid->Last_Output * (1.0f - factor);
}

static void f_Output_Limit_jie(PIDInstance_jie* pid) {
  if (pid->Output > pid->MaxOut) {
    pid->Output = pid->MaxOut;
  } else if (pid->Output < -pid->MaxOut) {
    pid->Output = -pid->MaxOut;
  }
}

static float f_FeedForward_jie(const PIDInstance_jie* pid) {
  const float delta_target = pid->target - pid->Last_target;
  float delta_ff;
#ifdef USE_TIME
  delta_ff = pid->Kf * delta_target / pid->dt;
#else
  delta_ff = pid->Kf * delta_target;
#endif
  if (delta_ff > pid->FeedForward_Max) {
    delta_ff = pid->FeedForward_Max;
  } else if (delta_ff < -pid->FeedForward_Max) {
    delta_ff = -pid->FeedForward_Max;
  }
  return delta_ff;
}

void PID_Init_Params_jie(PIDInstance_jie* pid, float kp, float ki, float kd,
                         float dt, float max_output, float max_integral,
                         float deadzone, PID_Improvement_jie_e improve_flags) {
  if (pid == NULL) {
    return;
  }

  memset(pid, 0, sizeof(PIDInstance_jie));
  pid->Kp = kp;
  pid->Ki = ki;
  pid->Kd = kd;
  pid->dt = (isfinite(dt) && (dt >= PID_INC_DT_MIN_S)) ? dt : PID_INC_DT_MIN_S;
  pid->MaxOut = fabsf(max_output);
  pid->IntegralLimit = fabsf(max_integral);
  pid->DeadBand = fabsf(deadzone);
  pid->Improve = improve_flags;

  pid->Derivative_LPF_RC = 0.1f;
  pid->Output_LPF_RC = 0.05f;
  pid->CoefA = pid->MaxOut * 0.5f;
  pid->CoefB = pid->MaxOut * 0.1f;
  pid->Kf = 0.0f;
  pid->FeedForward_Max = pid->MaxOut * 0.5f;

#ifdef USE_TIME
  (void)DWT_GetDeltaT(&pid->DWT_CNT);
#endif
}

float PID_Calculate_jie(PIDInstance_jie* pid, float target, float actual) {
  if ((pid == NULL) || !isfinite(target) || !isfinite(actual)) {
    return 0.0f;
  }

#ifdef USE_TIME
  float dt = DWT_GetDeltaT(&pid->DWT_CNT);
  if (!isfinite(dt) || (dt < PID_INC_DT_MIN_S)) {
    dt = PID_INC_DT_MIN_S;
  } else if (dt > PID_INC_DT_MAX_S) {
    dt = PID_INC_DT_MAX_S;
  }
  pid->dt = dt;
#else
  if (!isfinite(pid->dt) || (pid->dt < PID_INC_DT_MIN_S)) {
    pid->dt = PID_INC_DT_MIN_S;
  }
#endif

  const float new_err = target - actual;
  if (pid->SampleCount == 0U) {
    /* 首拍对齐历史值，避免刚初始化或复位后接入产生比例/微分/前馈尖峰。 */
    pid->actual = actual;
    pid->Last_actual = actual;
    pid->Last_actual_pre = actual;
    pid->target = target;
    pid->Last_target = target;
    pid->Err = new_err;
    pid->Last_Err = new_err;
    pid->Err_Pre = new_err;
    pid->SampleCount = 1U;
  } else {
    pid->Last_actual_pre =
        (pid->SampleCount == 1U) ? pid->actual : pid->Last_actual;
    pid->Last_actual = pid->actual;
    pid->Last_target = pid->target;

    pid->actual = actual;
    pid->target = target;

    pid->Err_Pre = (pid->SampleCount == 1U) ? pid->Err : pid->Last_Err;
    pid->Last_Err = pid->Err;
    pid->Err = new_err;
    if (pid->SampleCount < 2U) {
      pid->SampleCount = 2U;
    }
  }

  if (fabsf(pid->Err) <= pid->DeadBand) {
    pid->Output_Inc = 0.0f;
    pid->Iout = 0.0f;
    return pid->Output;
  }

  pid->Pout = pid->Kp * (pid->Err - pid->Last_Err);

#ifdef USE_TIME
  pid->Iout = pid->Ki * pid->Err * pid->dt;
#else
  pid->Iout = pid->Ki * pid->Err;
#endif

  if (pid->Improve & PID_INC_TRAPEZOID_INTEGRAL) {
    f_Trapezoid_Intergral_jie(pid);
  }
  if (pid->Improve & PID_INC_CHANGING_INTEGRATION_RATE) {
    f_Changing_Integration_Rate_jie(pid);
  }
  if (pid->Improve & PID_INC_INTEGRAL_LIMIT) {
    f_Integral_Limit_jie(pid);
  }

  float raw_dout = 0.0f;
  if (pid->Improve & PID_INC_DERIVATIVE_ON_MEASUREMENT) {
    raw_dout = f_Derivative_On_Measurement_jie(pid);
  } else if (pid->Kd != 0.0f) {
#ifdef USE_TIME
    raw_dout =
        pid->Kd * (pid->Err - 2.0f * pid->Last_Err + pid->Err_Pre) / pid->dt;
#else
    raw_dout = pid->Kd * (pid->Err - 2.0f * pid->Last_Err + pid->Err_Pre);
#endif
  }

  if (pid->Improve & PID_INC_DERIVATIVE_FILTER) {
    f_Derivative_Filter_jie(pid, raw_dout);
  } else {
    pid->Dout = raw_dout;
    pid->Last_Dout = raw_dout;
  }

  float feedforward = 0.0f;
  if (pid->Improve & PID_INC_FEEDFORWARD) {
    feedforward = f_FeedForward_jie(pid);
  }

  pid->Output_Inc = pid->Pout + pid->Iout + pid->Dout + feedforward;
  const float raw_output = pid->Last_Output + pid->Output_Inc;

  if (pid->Improve & PID_INC_OUTPUT_FILTER) {
    f_Output_Filter_jie(pid, raw_output);
  } else {
    pid->Output = raw_output;
  }

  if (!isfinite(pid->Output)) {
    pid->Output = 0.0f;
    pid->Output_Inc = 0.0f;
  }

  f_Output_Limit_jie(pid);
  pid->Last_Output = pid->Output;

  return pid->Output;
}

float PID_Get_Increment_jie(PIDInstance_jie* pid) {
  if (pid == NULL) {
    return 0.0f;
  }
  return pid->Output_Inc;
}

void PID_Reset_jie(PIDInstance_jie* pid) {
  if (pid == NULL) {
    return;
  }

  pid->actual = 0.0f;
  pid->Last_actual = 0.0f;
  pid->Last_actual_pre = 0.0f;
  pid->target = 0.0f;
  pid->Last_target = 0.0f;

  pid->Err = 0.0f;
  pid->Last_Err = 0.0f;
  pid->Err_Pre = 0.0f;

  pid->Pout = 0.0f;
  pid->Iout = 0.0f;
  pid->Dout = 0.0f;

  pid->Output = 0.0f;
  pid->Output_Inc = 0.0f;
  pid->Last_Output = 0.0f;
  pid->Last_Dout = 0.0f;
  pid->SampleCount = 0U;

#ifdef USE_TIME
  (void)DWT_GetDeltaT(&pid->DWT_CNT);
#endif
}
