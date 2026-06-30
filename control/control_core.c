#include "control_core.h"

#include "control_config.h"
#include "control_pid.h"
#include "imu_adapter.h"
#include "motor_adapter.h"

#include <math.h>

#define CONTROL_CORE_DT_SEC             (0.002f)
#define CONTROL_CORE_SPEED_DT_SEC       (0.008f)

Control_Core_State_t control_core_state;

static Control_PID_t control_pid_angle;
static Control_PID_t control_pid_gyro;
static Control_PID_t control_pid_speed;
static Control_PID_t control_pid_turn;
static uint8 control_speed_loop_divider = 0;
static uint8 control_last_cal_done = 0;
static uint16 control_recent_stats_tick_count = 0;

// Initial references from reference/PID.c Control_Unit rows:
// Pitch_Angle_Controler, Pitch_Gyro_Controler, Speed_Controler, Turn_Gyro_Controler.
static const Control_PID_Config_t control_angle_pid_config =
{
    0, 1, 0,
    35.0f, 0.0f, 20.0f,
    140.0f, 0.0f, 140.0f,
    0.1f, 0.1f, -0.01f,
    1000.0f
};

static const Control_PID_Config_t control_gyro_pid_config =
{
    0, 1, 0,
    500.0f, 0.0f, 8000.0f,
    800.0f, 50.0f, 1200.0f,
    0.01f, 0.01f, 0.01f,
    8000.0f
};

static const Control_PID_Config_t control_speed_pid_config =
{
    0, 1, 0,
    400.0f, 0.0f, 30.0f,
    800.0f, 60.0f, 80.0f,
    -0.0001f, -0.00001f, -0.0001f,
    80.0f
};

static const Control_PID_Config_t control_turn_pid_config =
{
    0, 1, 0,
    600.0f, 0.0f, 8000.0f,
    160.0f, 0.0f, 120.0f,
    0.1f, 1.0f, 0.1f,
    7000.0f
};

static void control_core_zero_outputs(void)
{
    control_core_state.pitch_error = 0.0f;
    control_core_state.angle_error = 0.0f;
    control_core_state.gyro_error = 0.0f;
    control_core_state.speed_error = 0.0f;
    control_core_state.speed_integral = 0.0f;
    control_core_state.speed_p = 0.0f;
    control_core_state.speed_i = 0.0f;
    control_core_state.speed_average_filt = 0.0f;
    control_core_state.balance_p = 0.0f;
    control_core_state.balance_d = 0.0f;
    control_core_state.balance_out = 0.0f;
    control_core_state.speed_out = 0.0f;
    control_core_state.turn_out = 0.0f;
    control_core_state.balance_sum = 0.0f;
    control_core_state.balance_cmd_component = 0.0f;
    control_core_state.speed_cmd_component = 0.0f;
    control_core_state.motor_cmd_sum = 0.0f;
    control_core_state.motor_left_calc = 0.0f;
    control_core_state.motor_right_calc = 0.0f;
    control_core_state.motor_cmd_abs_max_recent = 0.0f;
    control_core_state.pitch_abs_max_recent = 0.0f;
    control_core_state.speed_abs_max_recent = 0.0f;
    control_recent_stats_tick_count = 0;
}

static void control_core_reset_pid_state(void)
{
    control_pid_reset(&control_pid_angle);
    control_pid_reset(&control_pid_gyro);
    control_pid_reset(&control_pid_speed);
    control_pid_reset(&control_pid_turn);
    control_speed_loop_divider = 0;
}

static void control_core_reset_runtime_state(void)
{
    control_core_state.target_pitch = CONTROL_TARGET_PITCH;
    control_core_state.target_pitch_gyro = 0.0f;
    control_core_state.target_speed = 0.0f;
    control_core_state.target_turn = 0.0f;
    control_core_state.soft_limit = 0.0f;
    control_core_state.armed = 0;
    control_core_state.arm_delay_tick = 0;
    control_core_state.soft_start_tick = 0;
    control_core_zero_outputs();
    control_core_reset_pid_state();
}

static float control_core_limit_calc(float value, float limit)
{
    return control_pid_constrain_float(value, -limit, limit);
}

static float control_core_apply_motor_deadzone(float value)
{
    if(fabsf(value) < CONTROL_MOTOR_DEADZONE)
    {
        return 0.0f;
    }

    return value;
}

static uint8 control_core_motor_output_enabled(void)
{
#if CONTROL_ENABLE_MOTOR_OUTPUT && !CONTROL_ENABLE_TARGET_PITCH_MEASURE && !CONTROL_ENABLE_MOTOR_SIGN_TEST
    return 1;
#else
    return 0;
#endif
}

static void control_core_reset_speed_integral(void)
{
    control_core_state.speed_integral = 0.0f;
    control_core_state.speed_i = 0.0f;
}

static void control_core_update_recent_stats(void)
{
    float motor_left_abs = fabsf(control_core_state.motor_left_calc);
    float motor_right_abs = fabsf(control_core_state.motor_right_calc);
    float motor_abs = motor_left_abs > motor_right_abs ? motor_left_abs : motor_right_abs;
    float pitch_abs = fabsf(control_core_state.pitch);
    float speed_abs = fabsf(control_core_state.speed_average_filt);

    if((0u == control_recent_stats_tick_count) ||
       (control_recent_stats_tick_count >= CONTROL_RECENT_STATS_WINDOW_TICKS))
    {
        control_core_state.motor_cmd_abs_max_recent = motor_abs;
        control_core_state.pitch_abs_max_recent = pitch_abs;
        control_core_state.speed_abs_max_recent = speed_abs;
        control_recent_stats_tick_count = 1u;
        return;
    }

    if(motor_abs > control_core_state.motor_cmd_abs_max_recent)
    {
        control_core_state.motor_cmd_abs_max_recent = motor_abs;
    }

    if(pitch_abs > control_core_state.pitch_abs_max_recent)
    {
        control_core_state.pitch_abs_max_recent = pitch_abs;
    }

    if(speed_abs > control_core_state.speed_abs_max_recent)
    {
        control_core_state.speed_abs_max_recent = speed_abs;
    }

    control_recent_stats_tick_count++;
}

static uint8 control_core_speed_integral_allowed(void)
{
    float current_pitch_error = control_core_state.target_pitch - control_core_state.pitch;

    if(!control_core_motor_output_enabled() ||
       !control_core_state.armed ||
       control_core_state.control_fault ||
       (fabsf(current_pitch_error) > SPEED_INTEGRAL_RESET_PITCH_ERROR_ABS))
    {
        return 0;
    }

    return 1;
}

static void control_core_update_soft_limit(void)
{
    if(!control_core_state.armed)
    {
        control_core_state.soft_start_tick = 0;
        control_core_state.soft_limit = 0.0f;
        return;
    }

    if(control_core_state.soft_start_tick < CONTROL_SOFT_START_TICKS)
    {
        control_core_state.soft_limit =
            ((float)MOTOR_DUTY_LIMIT * (float)control_core_state.soft_start_tick) /
            (float)CONTROL_SOFT_START_TICKS;
        control_core_state.soft_start_tick++;
    }
    else
    {
        control_core_state.soft_limit = (float)MOTOR_DUTY_LIMIT;
    }
}

void control_core_init(void)
{
    control_core_state.pitch = 0.0f;
    control_core_state.pitch_gyro = 0.0f;
    control_core_state.left_speed_raw = 0;
    control_core_state.right_speed_raw = 0;
    control_core_state.speed_average_raw = 0.0f;
    control_core_state.speed_average_filt = 0.0f;
    control_core_state.speed_diff_raw = 0.0f;
    control_core_state.target_pitch = CONTROL_TARGET_PITCH;
    control_core_state.target_pitch_gyro = 0.0f;
    control_core_state.target_speed = 0.0f;
    control_core_state.target_turn = 0.0f;
    control_core_state.soft_limit = 0.0f;
    control_core_state.armed = 0;
    control_core_state.arm_delay_tick = 0;
    control_core_state.soft_start_tick = 0;
    control_core_state.control_ready = 0;
    control_core_state.control_fault = 0;
    control_core_zero_outputs();

    control_pid_init(&control_pid_angle, &control_angle_pid_config);
    control_pid_init(&control_pid_gyro, &control_gyro_pid_config);
    control_pid_init(&control_pid_speed, &control_speed_pid_config);
    control_pid_init(&control_pid_turn, &control_turn_pid_config);
    control_speed_loop_divider = 0;
    control_last_cal_done = 0;
}

void control_core_2ms_task(const IMU_Data_t *imu, int16 left_speed_raw, int16 right_speed_raw)
{
#if !CONTROL_ENABLE_BALANCE_DEBUG_PD
    float angle_target;
    float angle_loop_out;
#endif

    if(0 == imu)
    {
        control_core_state.control_ready = 0;
        control_core_state.control_fault = 1;
        control_core_reset_runtime_state();
        return;
    }

    control_core_state.pitch = imu->angle.pitch_a;
    control_core_state.pitch_gyro = imu_adapter_get_pitch_gyro();
    control_core_state.left_speed_raw = left_speed_raw;
    control_core_state.right_speed_raw = right_speed_raw;
    control_core_state.speed_average_raw = ((float)left_speed_raw + (float)right_speed_raw) * 0.5f;
    control_core_state.speed_diff_raw = (float)left_speed_raw - (float)right_speed_raw;
    control_core_state.target_pitch = CONTROL_TARGET_PITCH;
    control_core_state.target_pitch_gyro = 0.0f;
    control_core_state.target_speed = 0.0f;
    control_core_state.target_turn = 0.0f;

    if(!imu_cal_done)
    {
        control_last_cal_done = 0;
        control_core_state.control_ready = 0;
        control_core_state.control_fault = 0;
        control_core_reset_runtime_state();
        return;
    }

    if(!control_last_cal_done)
    {
        control_core_reset_runtime_state();
        control_last_cal_done = 1;
        control_core_state.pitch = imu->angle.pitch_a;
        control_core_state.pitch_gyro = imu_adapter_get_pitch_gyro();
        control_core_state.left_speed_raw = left_speed_raw;
        control_core_state.right_speed_raw = right_speed_raw;
        control_core_state.speed_average_raw = ((float)left_speed_raw + (float)right_speed_raw) * 0.5f;
        control_core_state.speed_average_filt = control_core_state.speed_average_raw;
        control_core_state.speed_diff_raw = (float)left_speed_raw - (float)right_speed_raw;
    }

    if(!isfinite(control_core_state.pitch) ||
       !isfinite(control_core_state.pitch_gyro) ||
#if CONTROL_ENABLE_TARGET_PITCH_MEASURE
       (fabsf(control_core_state.pitch) > CONTROL_MEASURE_FAULT_PITCH_ABS))
#else
       (fabsf(control_core_state.pitch) > CONTROL_PITCH_FAULT_DEG))
#endif
    {
        control_core_state.control_ready = 0;
        control_core_state.control_fault = 1;
        control_core_reset_runtime_state();
        return;
    }

    if(control_core_state.control_fault)
    {
        control_core_state.control_ready = 0;
        control_core_reset_runtime_state();
        return;
    }

    if(!control_core_state.armed)
    {
        if(control_core_state.arm_delay_tick < CONTROL_ARM_DELAY_TICKS)
        {
            control_core_state.arm_delay_tick++;
        }

        if(control_core_state.arm_delay_tick >= CONTROL_ARM_DELAY_TICKS)
        {
            control_core_state.armed = 1;
            control_core_state.soft_start_tick = 0;
            control_core_state.soft_limit = 0.0f;
        }
    }
    control_core_update_soft_limit();

    control_core_state.control_ready = 1;
    control_core_state.turn_out = 0.0f;

#if CONTROL_ENABLE_SPEED_LOOP
    if(!control_core_speed_integral_allowed())
    {
        control_core_reset_speed_integral();
    }

    control_speed_loop_divider++;
    if(control_speed_loop_divider >= CONTROL_CORE_SPEED_LOOP_PERIOD_TICKS)
    {
        control_speed_loop_divider = 0;
        control_core_state.speed_average_filt =
            (SPEED_AVG_FILTER_KEEP * control_core_state.speed_average_filt) +
            (SPEED_AVG_FILTER_INPUT * control_core_state.speed_average_raw);
        control_core_state.speed_error =
            control_core_state.target_speed - control_core_state.speed_average_filt;
        control_core_state.speed_p = SPEED_KP * control_core_state.speed_error;

        if((SPEED_KI != 0.0f) && control_core_speed_integral_allowed())
        {
            control_core_state.speed_integral +=
                control_core_state.speed_error * CONTROL_CORE_SPEED_DT_SEC;
            control_core_state.speed_integral =
                control_core_limit_calc(control_core_state.speed_integral,
                                        SPEED_INTEGRAL_LIMIT);
        }
        else
        {
            control_core_reset_speed_integral();
        }

        control_core_state.speed_i = SPEED_KI * control_core_state.speed_integral;
        control_core_state.speed_out =
            control_core_limit_calc(control_core_state.speed_p +
                                    control_core_state.speed_i,
                                    SPEED_OUTPUT_LIMIT);
    }
#else
    control_speed_loop_divider = 0;
    control_core_state.speed_error = 0.0f;
    control_core_state.speed_p = 0.0f;
    control_core_reset_speed_integral();
    control_core_state.speed_out = 0.0f;
    control_pid_reset(&control_pid_speed);
#endif

#if CONTROL_ENABLE_BALANCE_DEBUG_PD
    control_pid_reset(&control_pid_angle);
    control_pid_reset(&control_pid_gyro);
    control_core_state.target_pitch = CONTROL_TARGET_PITCH;
    control_core_state.target_pitch_gyro = 0.0f;
    control_core_state.pitch_error = control_core_state.target_pitch - control_core_state.pitch;
    control_core_state.angle_error = control_core_state.pitch_error;
    control_core_state.gyro_error = 0.0f - control_core_state.pitch_gyro;
    control_core_state.balance_p = BALANCE_KP * control_core_state.pitch_error;
    control_core_state.balance_d = CONTROL_BALANCE_DEBUG_KD * control_core_state.gyro_error;
    control_core_state.balance_out = control_core_limit_calc(control_core_state.balance_p +
                                                             control_core_state.balance_d,
                                                             CONTROL_BALANCE_DEBUG_LIMIT);
#else
    angle_target = control_core_state.target_pitch + control_core_state.speed_out;
    control_core_state.pitch_error = angle_target - control_core_state.pitch;
    control_core_state.angle_error = control_core_state.pitch_error;
    control_core_state.gyro_error = control_core_state.target_pitch_gyro - control_core_state.pitch_gyro;
    angle_loop_out = control_pid_update(&control_pid_angle,
                                        angle_target,
                                        control_core_state.pitch,
                                        control_core_state.pitch_gyro,
                                        1,
                                        CONTROL_CORE_DT_SEC);

    control_core_state.balance_out = control_pid_update(&control_pid_gyro,
                                                        angle_loop_out,
                                                        control_core_state.pitch_gyro,
                                                        0.0f,
                                                        0,
                                                        CONTROL_CORE_DT_SEC);
    control_core_state.balance_p = control_pid_angle.output;
    control_core_state.balance_d = control_pid_gyro.output - control_pid_angle.output;
#endif

#if CONTROL_ENABLE_TURN_LOOP
    control_core_state.turn_out = control_pid_update(&control_pid_turn,
                                                     control_core_state.target_turn,
                                                     imu->data.gz_a,
                                                     0.0f,
                                                     0,
                                                     CONTROL_CORE_DT_SEC);
#else
    control_core_state.turn_out = 0.0f;
    control_pid_reset(&control_pid_turn);
#endif

    control_core_state.balance_sum = control_core_state.balance_out +
                                     control_core_state.speed_out;
    control_core_state.balance_cmd_component =
        CONTROL_BALANCE_OUTPUT_SIGN * control_core_state.balance_out;
    control_core_state.speed_cmd_component =
        CONTROL_BALANCE_OUTPUT_SIGN * control_core_state.speed_out;
    control_core_state.motor_cmd_sum = control_core_state.balance_cmd_component +
                                       control_core_state.speed_cmd_component;

#if CONTROL_ENABLE_TARGET_PITCH_MEASURE
    control_core_state.motor_left_calc = 0.0f;
    control_core_state.motor_right_calc = 0.0f;
    control_core_state.soft_limit = 0.0f;
#else
    if(control_core_state.armed)
    {
        float motor_cmd = control_core_limit_calc(control_core_state.motor_cmd_sum,
                                                  control_core_state.soft_limit);
        motor_cmd = control_core_apply_motor_deadzone(motor_cmd);
        control_core_state.motor_left_calc = motor_cmd;
        control_core_state.motor_right_calc = motor_cmd;
    }
    else
    {
        control_core_state.motor_left_calc = 0.0f;
        control_core_state.motor_right_calc = 0.0f;
    }
#endif

    control_core_update_recent_stats();
}

const Control_Core_State_t *control_core_get_state(void)
{
    return &control_core_state;
}
