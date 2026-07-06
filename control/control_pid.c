#include "control_pid.h"

#include "control_config.h"
#include "control_menu.h"

#include <math.h>

static uint8 control_pid_config_has_extension(const Control_PID_Config_t *config)
{
    if(0 == config)
    {
        return 0;
    }

    if((0u != config->nl_enable) ||
       (0.0f != config->nl_kp_amplitude) ||
       (0.0f != config->nl_kp_sensitivity) ||
       (0.0f != config->nl_ki_amplitude) ||
       (0.0f != config->nl_ki_sensitivity) ||
       (0.0f != config->nl_kd_amplitude) ||
       (0.0f != config->nl_kd_sensitivity) ||
       (0u != config->deriv_median_enable) ||
       (0u != config->adapt_kd_enable) ||
       (0.0f != config->adapt_kd_threshold))
    {
        return 1;
    }

    return 0;
}

static float control_pid_config_float_or_default(float value, float default_value)
{
    if((0.0f == value) || !isfinite(value))
    {
        return default_value;
    }

    return value;
}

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

static float control_pid_fuzzy_kd(float error_abs)
{
    static const float dff[5] =
    {
        CONTROL_PID_FUZZY_KD_E_RANGE,
        CONTROL_PID_FUZZY_KD_E_RANGE * 0.75f,
        CONTROL_PID_FUZZY_KD_E_RANGE * 0.5f,
        CONTROL_PID_FUZZY_KD_E_RANGE * 0.25f,
        0.0f
    };
    static const float uff[5] =
    {
        CONTROL_PID_FUZZY_KD_MIN,
        CONTROL_PID_FUZZY_KD_MIN + ((CONTROL_PID_FUZZY_KD_MAX - CONTROL_PID_FUZZY_KD_MIN) * 0.25f),
        CONTROL_PID_FUZZY_KD_MIN + ((CONTROL_PID_FUZZY_KD_MAX - CONTROL_PID_FUZZY_KD_MIN) * 0.5f),
        CONTROL_PID_FUZZY_KD_MIN + ((CONTROL_PID_FUZZY_KD_MAX - CONTROL_PID_FUZZY_KD_MIN) * 0.75f),
        CONTROL_PID_FUZZY_KD_MAX
    };
    static const uint8 rule_d[5] = {0u, 1u, 2u, 3u, 4u};
    float normalized_e;
    float weight;
    uint8 i;

    if(!isfinite(error_abs) || (CONTROL_PID_FUZZY_KD_E_RANGE <= 0.0f))
    {
        return CONTROL_PID_FUZZY_KD_MIN;
    }

    normalized_e = fminf(fabsf(error_abs), CONTROL_PID_FUZZY_KD_E_RANGE);

    if(normalized_e >= dff[0])
    {
        return uff[rule_d[0]];
    }
    if(normalized_e <= dff[4])
    {
        return uff[rule_d[4]];
    }

    i = 0u;
    while((i < 3u) && (normalized_e < dff[i + 1u]))
    {
        i++;
    }

    weight = (dff[i] - normalized_e) / (dff[i] - dff[i + 1u]);
    return (uff[rule_d[i]] * weight) + (uff[rule_d[i + 1u]] * (1.0f - weight));
}

float control_pid_nl_kp_factor(float error_abs, float amplitude, float sensitivity)
{
    float x;

    if(!isfinite(error_abs) || !isfinite(amplitude) ||
       !isfinite(sensitivity) || (sensitivity <= 0.0f))
    {
        return 1.0f;
    }

    x = fabsf(error_abs) / sensitivity;

    // Gaussian boost: Kp is strongest near zero error, then smoothly returns to base gain.
    return 1.0f + (amplitude * expf(-0.5f * x * x));
}

float control_pid_nl_ki_factor(float error_abs, float amplitude, float sensitivity)
{
    float x;

    if(!isfinite(error_abs) || !isfinite(amplitude) ||
       !isfinite(sensitivity) || (sensitivity <= 0.0f))
    {
        return 1.0f;
    }

    x = fabsf(error_abs) / sensitivity;

    return 1.0f + (amplitude * tanhf(x));
}

float control_pid_nl_kd_factor(float error_abs, float amplitude, float sensitivity)
{
    float x;

    if(!isfinite(error_abs) || !isfinite(amplitude) ||
       !isfinite(sensitivity) || (sensitivity <= 0.0f))
    {
        return 1.0f;
    }

    x = fabsf(error_abs) / sensitivity;

    return 1.0f + (amplitude * tanhf(x));
}

float control_pid_deriv_median_filter(float raw_deriv, float *prev1, float *prev2)
{
    float max_val;
    float min_val;
    float result;

    if((0 == prev1) || (0 == prev2))
    {
        return raw_deriv;
    }

    max_val = *prev2 > *prev1 ? *prev2 : *prev1;
    max_val = max_val > raw_deriv ? max_val : raw_deriv;

    min_val = *prev2 < *prev1 ? *prev2 : *prev1;
    min_val = min_val < raw_deriv ? min_val : raw_deriv;

    result = raw_deriv + *prev1 + *prev2 - max_val - min_val;

    *prev2 = *prev1;
    *prev1 = raw_deriv;

    return result;
}

void control_pid_init(Control_PID_t *pid, const Control_PID_Config_t *config)
{
    uint8 use_default_extension;

    if((0 == pid) || (0 == config))
    {
        return;
    }

    use_default_extension = !control_pid_config_has_extension(config);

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
    pid->nl_enable = use_default_extension ? 1u : config->nl_enable;
    pid->nl_kp_amplitude =
        control_pid_config_float_or_default(config->nl_kp_amplitude,
                                            CONTROL_PID_NL_KP_AMPLITUDE);
    pid->nl_kp_sensitivity =
        control_pid_config_float_or_default(config->nl_kp_sensitivity,
                                            CONTROL_PID_NL_KP_SENSITIVITY);
    pid->nl_ki_amplitude =
        control_pid_config_float_or_default(config->nl_ki_amplitude,
                                            CONTROL_PID_NL_KI_AMPLITUDE);
    pid->nl_ki_sensitivity =
        control_pid_config_float_or_default(config->nl_ki_sensitivity,
                                            CONTROL_PID_NL_KI_SENSITIVITY);
    pid->nl_kd_amplitude =
        control_pid_config_float_or_default(config->nl_kd_amplitude,
                                            CONTROL_PID_NL_KD_AMPLITUDE);
    pid->nl_kd_sensitivity =
        control_pid_config_float_or_default(config->nl_kd_sensitivity,
                                            CONTROL_PID_NL_KD_SENSITIVITY);
    pid->deriv_median_enable = use_default_extension ? 1u : config->deriv_median_enable;
    pid->adapt_kd_enable = use_default_extension ? 1u : config->adapt_kd_enable;
    pid->adapt_kd_threshold =
        control_pid_config_float_or_default(config->adapt_kd_threshold,
                                            CONTROL_PID_ADAPT_KD_THRESHOLD);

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
    pid->nl_factor_kp = 1.0f;
    pid->nl_factor_ki = 1.0f;
    pid->nl_factor_kd = 1.0f;
    pid->derivative_raw = 0.0f;
    pid->deriv_median_prev1 = 0.0f;
    pid->deriv_median_prev2 = 0.0f;
    pid->adaptable_kd = pid->kd;
}

float control_pid_update(Control_PID_t *pid,
                         float expect,
                         float feedback,
                         float derivative_input,
                         uint8 use_derivative_input,
                         float dt_sec)
{
    const Control_Menu_t *menu = control_menu_get_const();
    float derivative;
    float error_abs;
    float adapt_threshold;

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

    pid->derivative_raw = derivative;

    if(pid->deriv_median_enable && menu->features.pid_deriv_median_enable)
    {
        derivative = control_pid_deriv_median_filter(derivative,
                                                     &pid->deriv_median_prev1,
                                                     &pid->deriv_median_prev2);
    }

    if(pid->nl_enable && menu->features.pid_nonlinear_enable)
    {
        error_abs = fabsf(pid->err);
        if(menu->features.pid_adapt_kp_enable)
        {
            pid->nl_factor_kp = control_pid_nl_kp_factor(error_abs,
                                                         pid->nl_kp_amplitude,
                                                         pid->nl_kp_sensitivity);
        }
        else
        {
            pid->nl_factor_kp = 1.0f;
        }
        pid->nl_factor_ki = control_pid_nl_ki_factor(error_abs,
                                                     pid->nl_ki_amplitude,
                                                     pid->nl_ki_sensitivity);
        pid->nl_factor_kd = control_pid_nl_kd_factor(error_abs,
                                                     pid->nl_kd_amplitude,
                                                     pid->nl_kd_sensitivity);
    }
    else
    {
        pid->nl_factor_kp = 1.0f;
        pid->nl_factor_ki = 1.0f;
        pid->nl_factor_kd = 1.0f;
    }

    if(pid->adapt_kd_enable && menu->features.pid_fuzzy_kd_enable)
    {
        error_abs = fabsf(pid->err);
        pid->adaptable_kd = control_pid_fuzzy_kd(error_abs);
    }
    else if(pid->adapt_kd_enable && menu->features.pid_adapt_kd_enable)
    {
        adapt_threshold = pid->adapt_kd_threshold;
        if((adapt_threshold <= 0.0f) || !isfinite(adapt_threshold))
        {
            adapt_threshold = CONTROL_PID_ADAPT_KD_THRESHOLD;
        }

        pid->adaptable_kd = pid->kd * (1.0f + (fabsf(derivative) / adapt_threshold));
    }
    else
    {
        pid->adaptable_kd = pid->kd;
    }

    pid->last_output = pid->output;
    pid->output = (pid->scale_kp * pid->kp * pid->nl_factor_kp * pid->err) +
                  pid->integral +
                  (pid->scale_kd * pid->adaptable_kd * pid->nl_factor_kd * derivative);

    pid->output = control_pid_constrain_float(pid->output,
                                              -pid->output_limit,
                                              pid->output_limit);
    return pid->output;
}
