#include "control_pid.h"

#include <math.h>

float control_pid_constrain_float(float value, float low, float high)
{
    if(value < low)
    {
        return low;
    }
    if(value > high)
    {
        return high;
    }
    return value;
}

void control_pid_init(Control_PID_t *pid, const Control_PID_Config_t *config)
{
    if((0 == pid) || (0 == config))
    {
        return;
    }

    pid->err_limit_enable = config->err_limit_enable;
    pid->integral_limit_enable = config->integral_limit_enable;
    pid->integral_separation_enable = config->integral_separation_enable;
    pid->err_max = config->err_max;
    pid->integral_separation_err = config->integral_separation_err;
    pid->integral_max = config->integral_max;
    pid->kp = config->kp;
    pid->ki = config->ki;
    pid->kd = config->kd;
    pid->scale_kp = config->scale_kp;
    pid->scale_ki = config->scale_ki;
    pid->scale_kd = config->scale_kd;
    pid->output_limit = config->output_limit;

    control_pid_reset(pid);
}

void control_pid_reset(Control_PID_t *pid)
{
    if(0 == pid)
    {
        return;
    }

    pid->expect = 0.0f;
    pid->feedback = 0.0f;
    pid->err = 0.0f;
    pid->last_err = 0.0f;
    pid->integral = 0.0f;
    pid->output = 0.0f;
    pid->last_output = 0.0f;
}

float control_pid_update(Control_PID_t *pid,
                         float expect,
                         float feedback,
                         float derivative_input,
                         uint8 use_derivative_input,
                         float dt_sec)
{
    float derivative;

    if((0 == pid) || !isfinite(expect) || !isfinite(feedback))
    {
        return 0.0f;
    }

    pid->expect = expect;
    pid->feedback = feedback;
    pid->last_err = pid->err;
    pid->err = pid->expect - pid->feedback;

    if(pid->err_limit_enable)
    {
        pid->err = control_pid_constrain_float(pid->err, -pid->err_max, pid->err_max);
    }

    if(!pid->integral_separation_enable ||
       (fabsf(pid->err) <= pid->integral_separation_err))
    {
        pid->integral += pid->scale_ki * pid->ki * pid->err * dt_sec;
    }

    if(pid->integral_limit_enable)
    {
        pid->integral = control_pid_constrain_float(pid->integral,
                                                    -pid->integral_max,
                                                    pid->integral_max);
    }

    if(use_derivative_input && isfinite(derivative_input))
    {
        derivative = derivative_input;
    }
    else
    {
        derivative = pid->err - pid->last_err;
    }

    pid->last_output = pid->output;
    pid->output = (pid->scale_kp * pid->kp * pid->err) +
                  pid->integral +
                  (pid->scale_kd * pid->kd * derivative);

    pid->output = control_pid_constrain_float(pid->output,
                                              -pid->output_limit,
                                              pid->output_limit);
    return pid->output;
}
