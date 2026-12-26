/**
 * @file pid_location.c
 * @author wanghongxi
 * @author modified by neozng
 * @brief  位置式 PID 控制器实现（线程可重入 + dt/除零保护）
 */
#include "pid_location.h"

#include <math.h>
#include <string.h>

#include "bsp_dwt.h"

#define PID_DT_MIN_S (1.0e-5f)
#define PID_DT_MAX_S (0.1f)
#define PID_BLOCKED_COUNT_THRESHOLD (500U)

//* ================= 位置式 PID 优化环节实现 =================

static void f_Trapezoid_Intergral(PIDInstance* pid) {
  pid->ITerm = pid->Ki * ((pid->Err + pid->Last_Err) * 0.5f) * pid->dt;
}

static void f_Changing_Integration_Rate(PIDInstance* pid) {
  if (pid->Err * pid->Iout > 0.0f) {
    const float abs_err = fabsf(pid->Err);
    if (abs_err <= pid->CoefB) {
      return;
    }
    if ((pid->CoefA > 0.0f) && (abs_err <= (pid->CoefA + pid->CoefB))) {
      pid->ITerm *= (pid->CoefA - abs_err + pid->CoefB) / pid->CoefA;
    } else {
      pid->ITerm = 0.0f;
    }
  }
}

//! 积分限幅（纯栈上局部变量，多任务并发可重入）
static void f_Integral_Limit(PIDInstance* pid) {
  const float temp_Iout = pid->Iout + pid->ITerm;
  const float temp_Output = pid->Pout + temp_Iout + pid->Dout;
  if ((fabsf(temp_Output) > pid->MaxOut) && ((temp_Output * pid->Err) > 0.0f)) {
    pid->ITerm = 0.0f;
  }

  const float next_Iout = pid->Iout + pid->ITerm;
  if (next_Iout > pid->IntegralLimit) {
    pid->ITerm = 0.0f;
    pid->Iout = pid->IntegralLimit;
  } else if (next_Iout < -pid->IntegralLimit) {
    pid->ITerm = 0.0f;
    pid->Iout = -pid->IntegralLimit;
  }
}

static void f_Derivative_On_Measurement(PIDInstance* pid) {
  if (pid->Kd == 0.0f) {
    pid->Dout = 0.0f;
    return;
  }
  pid->Dout = pid->Kd * (pid->Last_Measure - pid->Measure) / pid->dt;
}

static void f_Derivative_Filter(PIDInstance* pid) {
  const float denom = pid->Derivative_LPF_RC + pid->dt;
  if (denom <= 0.0f) {
    return;
  }
  pid->Dout = (pid->Dout * pid->dt + pid->Last_Dout * pid->Derivative_LPF_RC) /
              denom;
}

static void f_Output_Filter(PIDInstance* pid) {
  const float denom = pid->Output_LPF_RC + pid->dt;
  if (denom <= 0.0f) {
    return;
  }
  pid->Output =
      (pid->Output * pid->dt + pid->Last_Output * pid->Output_LPF_RC) / denom;
}

static void f_Output_Limit(PIDInstance* pid) {
  if (pid->Output > pid->MaxOut) {
    pid->Output = pid->MaxOut;
  }
  if (pid->Output < -pid->MaxOut) {
    pid->Output = -pid->MaxOut;
  }
}

static void f_PID_ErrorHandle(PIDInstance* pid) {
  if ((fabsf(pid->Output) < (pid->MaxOut * 0.001f)) ||
      (fabsf(pid->Ref) < 0.0001f)) {
    return;
  }

  if ((fabsf(pid->Ref - pid->Last_Measure) / fabsf(pid->Ref)) > 0.95f) {
    pid->ERRORHandler.ERRORCount++;
  } else {
    pid->ERRORHandler.ERRORCount = 0U;
    pid->ERRORHandler.ERRORType &= ~PID_MOTOR_BLOCKED_ERROR;
  }

  if (pid->ERRORHandler.ERRORCount > PID_BLOCKED_COUNT_THRESHOLD) {
    pid->ERRORHandler.ERRORType = PID_MOTOR_BLOCKED_ERROR;
  }
}

//* ================= 位置式 PID 外部算法接口 =================

void PIDInit(PIDInstance* pid, float kp, float ki, float kd, float max_output,
             float max_integral, float deadzone,
             PID_Improvement_e improve_flags, float coef_a, float coef_b,
             float output_lpf_rc, float derivative_lpf_rc) {
  if (pid == NULL) {
    return;
  }

  memset(pid, 0, sizeof(PIDInstance));
  pid->Kp = kp;
  pid->Ki = ki;
  pid->Kd = kd;
  pid->MaxOut = fabsf(max_output);
  pid->IntegralLimit = fabsf(max_integral);
  pid->DeadBand = fabsf(deadzone);
  pid->Improve = improve_flags;
  pid->CoefA = coef_a;
  pid->CoefB = coef_b;
  pid->Output_LPF_RC = (output_lpf_rc > 0.0f) ? output_lpf_rc : 0.0f;
  pid->Derivative_LPF_RC =
      (derivative_lpf_rc > 0.0f) ? derivative_lpf_rc : 0.0f;
  (void)DWT_GetDeltaT(&pid->DWT_CNT);
}

float PIDCalculate(PIDInstance* pid, float target, float actual) {
  if ((pid == NULL) || !isfinite(target) || !isfinite(actual)) {
    return 0.0f;
  }

  if (pid->Improve & PID_ErrorHandle) {
    f_PID_ErrorHandle(pid);
  }

  float dt = DWT_GetDeltaT(&pid->DWT_CNT);
  if (!isfinite(dt) || (dt < PID_DT_MIN_S)) {
    dt = PID_DT_MIN_S;
  } else if (dt > PID_DT_MAX_S) {
    dt = PID_DT_MAX_S;
  }
  pid->dt = dt;

  pid->Measure = actual;
  pid->Ref = target;
  pid->Err = pid->Ref - pid->Measure;
  if (pid->HasLastSample == 0U) {
    /* 首拍对齐历史值，避免刚初始化或复位后接入运动电机产生微分冲击。 */
    pid->Last_Measure = pid->Measure;
    pid->Last_Err = pid->Err;
    pid->HasLastSample = 1U;
  }

  if (fabsf(pid->Err) > pid->DeadBand) {
    pid->Pout = pid->Kp * pid->Err;
    pid->ITerm = pid->Ki * pid->Err * pid->dt;
    pid->Dout = (pid->Kd != 0.0f)
                    ? (pid->Kd * (pid->Err - pid->Last_Err) / pid->dt)
                    : 0.0f;

    if (pid->Improve & PID_Trapezoid_Intergral) {
      f_Trapezoid_Intergral(pid);
    }
    if (pid->Improve & PID_ChangingIntegrationRate) {
      f_Changing_Integration_Rate(pid);
    }
    if (pid->Improve & PID_Derivative_On_Measurement) {
      f_Derivative_On_Measurement(pid);
    }
    if (pid->Improve & PID_DerivativeFilter) {
      f_Derivative_Filter(pid);
    }
    if (pid->Improve & PID_Integral_Limit) {
      f_Integral_Limit(pid);
    }

    pid->Iout += pid->ITerm;
    pid->Output = pid->Pout + pid->Iout + pid->Dout;

    if (pid->Improve & PID_OutputFilter) {
      f_Output_Filter(pid);
    }
    f_Output_Limit(pid);
  } else {
    pid->Pout = 0.0f;
    pid->Dout = 0.0f;
    pid->ITerm = 0.0f;
    pid->Iout = 0.0f;
    pid->Output = 0.0f;
  }

  if (!isfinite(pid->Output)) {
    pid->Pout = 0.0f;
    pid->Iout = 0.0f;
    pid->Dout = 0.0f;
    pid->ITerm = 0.0f;
    pid->Output = 0.0f;
  }

  pid->Last_Measure = pid->Measure;
  pid->Last_Output = pid->Output;
  pid->Last_Dout = pid->Dout;
  pid->Last_Err = pid->Err;
  pid->Last_ITerm = pid->ITerm;

  return pid->Output;
}

void PIDReset(PIDInstance* pid) {
  if (pid == NULL) {
    return;
  }

  pid->Measure = 0.0f;
  pid->Last_Measure = 0.0f;
  pid->Ref = 0.0f;
  pid->Err = 0.0f;
  pid->Last_Err = 0.0f;
  pid->Last_ITerm = 0.0f;

  pid->Pout = 0.0f;
  pid->Iout = 0.0f;
  pid->Dout = 0.0f;
  pid->ITerm = 0.0f;
  pid->Output = 0.0f;
  pid->Last_Output = 0.0f;
  pid->Last_Dout = 0.0f;

  pid->ERRORHandler.ERRORCount = 0U;
  pid->ERRORHandler.ERRORType = PID_ERROR_NONE;
  pid->dt = 0.0f;
  pid->HasLastSample = 0U;
  (void)DWT_GetDeltaT(&pid->DWT_CNT);
}
