#ifndef CONTROL_PID_H
#define CONTROL_PID_H

#include "zf_common_typedef.h"

typedef struct
{
    uint8 err_limit_enable;
    uint8 integral_limit_enable;
    uint8 integral_separation_enable;
    float expect;
    float feedback;
    float err;
    float last_err;
    float err_max;
    float integral_separation_err;
    float integral;
    float integral_max;
    float kp;
    float ki;
    float kd;
    float scale_kp;
    float scale_ki;
    float scale_kd;
    float output;
    float last_output;
    float output_limit;
    uint8 nl_enable;
    float nl_kp_amplitude;
    float nl_kp_sensitivity;
    float nl_ki_amplitude;
    float nl_ki_sensitivity;
    float nl_kd_amplitude;
    float nl_kd_sensitivity;
    uint8 deriv_median_enable;
    uint8 adapt_kd_enable;
    float adapt_kd_threshold;
    float nl_factor_kp;
    float nl_factor_ki;
    float nl_factor_kd;
    float derivative_raw;
    float deriv_median_prev1;
    float deriv_median_prev2;
    float adaptable_kd;
} Control_PID_t;

typedef struct
{
    uint8 err_limit_enable;
    uint8 integral_limit_enable;
    uint8 integral_separation_enable;
    float err_max;
    float integral_separation_err;
    float integral_max;
    float kp;
    float ki;
    float kd;
    float scale_kp;
    float scale_ki;
    float scale_kd;
    float output_limit;
    uint8 nl_enable;
    float nl_kp_amplitude;
    float nl_kp_sensitivity;
    float nl_ki_amplitude;
    float nl_ki_sensitivity;
    float nl_kd_amplitude;
    float nl_kd_sensitivity;
    uint8 deriv_median_enable;
    uint8 adapt_kd_enable;
    float adapt_kd_threshold;
} Control_PID_Config_t;

void control_pid_init(Control_PID_t *pid, const Control_PID_Config_t *config);
void control_pid_reset(Control_PID_t *pid);
float control_pid_update(Control_PID_t *pid,
                         float expect,
                         float feedback,
                         float derivative_input,
                         uint8 use_derivative_input,
                         float dt_sec);
float control_pid_constrain_float(float value, float low, float high);
float control_pid_nl_kp_factor(float error_abs, float amplitude, float sensitivity);
float control_pid_nl_ki_factor(float error_abs, float amplitude, float sensitivity);
float control_pid_nl_kd_factor(float error_abs, float amplitude, float sensitivity);
float control_pid_deriv_median_filter(float raw_deriv, float *prev1, float *prev2);

#endif
