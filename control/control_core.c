#include "control_core.h"

#include "control_config.h"
#include "control_filter.h"
#include "control_menu.h"
#include "control_pid.h"
#include "imu_adapter.h"
#include "kalman_speed.h"
#include "motor_adapter.h"

#include <math.h>

#define CONTROL_CORE_DT_SEC             (0.002f)
#define CONTROL_CORE_SPEED_DT_SEC       (0.008f)
#define CONTROL_CORE_DEG_TO_RAD         (0.017453292519943295f)

Control_Core_State_t control_core_state;

#if CONTROL_ENABLE_GYRO_FILTER
static Butter_BufferData control_gyro_filter_buf;
static Butter_Parameter control_gyro_filter_param;
#endif

static Control_PID_t control_pid_angle;
static Control_PID_t control_pid_gyro;
static Control_PID_t control_pid_speed;
static Control_PID_t control_pid_turn;
static Control_PID_t control_pid_bridge_yaw;
static KalmanSpeed_t control_speed_kalman;
static Control_Balance_Mode_t control_balance_mode;
static uint8 control_angle_loop_divider = 0;
static uint8 control_speed_loop_divider = 0;
static uint8 control_last_cal_done = 0;
static uint16 control_recent_stats_tick_count = 0;
static uint8 control_pick_up_flag = 0;
static uint16 control_pick_up_c0 = 0;
static uint16 control_pick_up_c1 = 0;
static uint16 control_pick_up_c2 = 0;
static float control_core_target_turn_command = 0.0f;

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

static const Control_PID_Config_t control_bridge_yaw_pid_config =
{
    0, 1, 0,
    600.0f, 0.0f, 14.0f,
    300.0f, 0.0f, 10.0f,
    0.1f, 0.1f, -0.1f,
    6000.0f
};

static void control_core_reset_filter_state(void)
{
#if CONTROL_ENABLE_GYRO_FILTER
    const Control_Menu_t *menu = control_menu_get_const();

    Control_Device_LPF_Init_Buffer(&control_gyro_filter_buf,
                                   menu->tuning.lpf_bypass_samples);
    Set_Cutoff_Frequency(CONTROL_FILTER_SAMPLE_FREQ_HZ,
                         CONTROL_GYRO_FILTER_CUTOFF_HZ,
                         &control_gyro_filter_param);
#endif
}

static float control_core_finite_or_default(float value, float default_value)
{
    if(isfinite(value))
    {
        return value;
    }

    return default_value;
}

static float control_core_positive_or_default(float value, float default_value)
{
    if(isfinite(value) && (value > 0.0f))
    {
        return value;
    }

    return default_value;
}

static void control_core_reset_balance_mode_defaults(void)
{
    control_balance_mode.bridge = 0;
    control_balance_mode.ramp = 0;
    control_balance_mode.hengduanroad = 0;
    control_balance_mode.n1 = 0;
    control_balance_mode.jump_flag = 0;
    control_balance_mode.target_speed = CONTROL_TARGET_SPEED_DEFAULT;
    control_balance_mode.target_turn = 0.0f;
    control_balance_mode.curvature = 0.0f;
    control_balance_mode.road_yaw_target = 0.0f;
    control_balance_mode.bridge_yaw_target = 0.0f;
    control_balance_mode.bridge_base_y = LEG_BRIDGE_BASE_Y;
    control_balance_mode.ramp_y = LEG_RAMP_Y;
    control_balance_mode.bridge_speed[0] = CONTROL_BRIDGE_SPEED_STAGE1;
    control_balance_mode.bridge_speed[1] = CONTROL_BRIDGE_SPEED_STAGE2;
    control_balance_mode.bridge_speed[2] = CONTROL_BRIDGE_SPEED_STAGE3;
    control_balance_mode.bridge_speed[3] = CONTROL_BRIDGE_SPEED_STAGE4;
    control_balance_mode.jump_raise_end_ticks = LEG_JUMP_RAISE_END_TICKS;
}

static float control_core_select_target_speed(void)
{
    uint8 bridge = control_balance_mode.bridge;

    if((bridge >= 1u) && (bridge <= 4u))
    {
        return control_balance_mode.bridge_speed[bridge - 1u];
    }

    return control_balance_mode.target_speed;
}

static float control_core_select_speed_output_limit(const Control_Menu_PID_t *speed_pid)
{
    float default_limit = (0 != speed_pid) ? speed_pid->output_limit :
                          CONTROL_SPEED_OUTPUT_LIMIT_NORMAL;

    if(control_balance_mode.ramp)
    {
        return CONTROL_SPEED_OUTPUT_LIMIT_RAMP;
    }

    if(control_balance_mode.bridge > 2u)
    {
        return CONTROL_SPEED_OUTPUT_LIMIT_BRIDGE;
    }

    return control_core_positive_or_default(default_limit,
                                            CONTROL_SPEED_OUTPUT_LIMIT_NORMAL);
}

static float control_core_select_speed_integral_limit(const Control_Menu_PID_t *speed_pid)
{
    float default_limit = (0 != speed_pid) ? speed_pid->integral_limit :
                          SPEED_INTEGRAL_LIMIT;

    if(2u == control_balance_mode.bridge)
    {
        return CONTROL_SPEED_INTEGRAL_LIMIT_BRIDGE2;
    }

    return control_core_positive_or_default(default_limit, SPEED_INTEGRAL_LIMIT);
}

static float control_core_calc_target_turn(void)
{
    float speed_for_turn = control_core_state.speed_average_raw;
    float curvature_turn = 0.0f;

    if(isfinite(control_balance_mode.curvature) && isfinite(speed_for_turn))
    {
        curvature_turn = control_balance_mode.curvature * speed_for_turn;
    }

    return control_balance_mode.target_turn + control_core_target_turn_command +
           curvature_turn;
}

static void control_core_reset_pick_up_state(void)
{
    control_pick_up_flag = 0;
    control_pick_up_c0 = 0;
    control_pick_up_c1 = 0;
    control_pick_up_c2 = 0;
}

static void control_core_apply_pid_menu(Control_PID_t *pid, const Control_Menu_PID_t *config)
{
    if((0 == pid) || (0 == config))
    {
        return;
    }

    pid->kp = config->kp;
    pid->ki = config->ki;
    pid->kd = config->kd;
    pid->scale_kp = config->scale_kp;
    pid->scale_ki = config->scale_ki;
    pid->scale_kd = config->scale_kd;
    pid->integral_max = config->integral_limit;
    pid->output_limit = config->output_limit;
}

static void control_core_zero_outputs(void)
{
    control_core_state.pitch_error = 0.0f;
    control_core_state.angle_error = 0.0f;
    control_core_state.gyro_error = 0.0f;
    control_core_state.speed_error = 0.0f;
    control_core_state.speed_integral = 0.0f;
    control_core_state.speed_last_error = 0.0f;
    control_core_state.speed_p = 0.0f;
    control_core_state.speed_i = 0.0f;
    control_core_state.speed_d = 0.0f;
    control_core_state.speed_average_filt = 0.0f;
    control_core_state.speed_accel_forward = 0.0f;
    control_core_state.speed_kalman_bias = 0.0f;
    control_core_state.balance_integral = 0.0f;
    control_core_state.balance_p = 0.0f;
    control_core_state.balance_i = 0.0f;
    control_core_state.balance_d = 0.0f;
    control_core_state.balance_out = 0.0f;
    control_core_state.speed_out = 0.0f;
    control_core_state.turn_out = 0.0f;
    control_core_state.yaw_error = 0.0f;
    control_core_state.yaw_out = 0.0f;
    control_core_state.balance_sum = 0.0f;
    control_core_state.balance_cmd_component = 0.0f;
    control_core_state.speed_cmd_component = 0.0f;
    control_core_state.motor_cmd_sum = 0.0f;
    control_core_state.motor_left_calc = 0.0f;
    control_core_state.motor_right_calc = 0.0f;
    control_core_state.motor_left_last = 0.0f;
    control_core_state.motor_right_last = 0.0f;
    control_core_state.motor_cmd_abs_max_recent = 0.0f;
    control_core_state.pitch_abs_max_recent = 0.0f;
    control_core_state.speed_abs_max_recent = 0.0f;
    control_core_state.speed_measurement_valid = 0;
    control_core_state.pick_up_detected = 0;
    control_recent_stats_tick_count = 0;
}

static void control_core_reset_pid_state(void)
{
    control_pid_reset(&control_pid_angle);
    control_pid_reset(&control_pid_gyro);
    control_pid_reset(&control_pid_speed);
    control_pid_reset(&control_pid_turn);
    control_pid_reset(&control_pid_bridge_yaw);
    control_core_reset_filter_state();
#if CONTROL_ENABLE_SPEED_KALMAN
    KalmanSpeed_Reset(&control_speed_kalman);
#endif
    control_angle_loop_divider = 0;
    control_speed_loop_divider = 0;
}

static void control_core_reset_runtime_state(void)
{
    control_core_state.target_pitch = CONTROL_TARGET_PITCH;
    control_core_state.target_pitch_gyro = 0.0f;
    control_core_state.target_speed = 0.0f;
    control_core_state.target_turn = 0.0f;
    control_core_target_turn_command = 0.0f;
    control_core_state.soft_limit = 0.0f;
    control_core_state.armed = 0;
    control_core_state.arm_delay_tick = 0;
    control_core_state.soft_start_tick = 0;
    control_core_zero_outputs();
    control_core_reset_pick_up_state();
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

static float control_core_smooth_motor_output(float new_output, float last_output, float rate)
{
    if(!isfinite(last_output))
    {
        last_output = 0.0f;
    }
    if(!isfinite(new_output))
    {
        return last_output;
    }
    if(!isfinite(rate) || (rate <= 0.0f))
    {
        return last_output;
    }
    if(rate >= 1.0f)
    {
        return new_output;
    }

    return ((new_output - last_output) * rate) + last_output;
}

static uint8 control_core_motor_output_enabled(void)
{
#if CONTROL_ENABLE_MOTOR_OUTPUT && !CONTROL_ENABLE_TARGET_PITCH_MEASURE && !CONTROL_ENABLE_MOTOR_SIGN_TEST
    return control_menu_get_const()->features.motor_output_enable ? 1u : 0u;
#else
    return 0;
#endif
}

static void control_core_reset_speed_integral(void)
{
    control_core_state.speed_integral = 0.0f;
    control_core_state.speed_i = 0.0f;
}

static void control_core_reset_balance_integral(void)
{
    control_core_state.balance_integral = 0.0f;
    control_core_state.balance_i = 0.0f;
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
    const Control_Menu_t *menu = control_menu_get_const();
    float current_pitch_error = control_core_state.target_pitch - control_core_state.pitch;

    if(!control_core_motor_output_enabled() ||
       !control_core_state.armed ||
       control_core_state.control_fault ||
       (fabsf(current_pitch_error) >
        menu->pid[CONTROL_MENU_PID_SPEED].integral_reset_error_abs))
    {
        return 0;
    }

    return 1;
}

static uint8 control_core_balance_integral_allowed(void)
{
    const Control_Menu_t *menu = control_menu_get_const();
    float current_pitch_error = control_core_state.target_pitch - control_core_state.pitch;

    if(!control_core_motor_output_enabled() ||
       !control_core_state.armed ||
       control_core_state.control_fault ||
       (fabsf(current_pitch_error) >
        menu->pid[CONTROL_MENU_PID_BALANCE].integral_reset_error_abs))
    {
        return 0;
    }

    return 1;
}

static float control_core_estimate_forward_accel(const IMU_Data_t *imu)
{
    float pitch_rad;
    float accel_g;

    if((0 == imu) || !isfinite(imu->data.ax) || !isfinite(imu->angle.pitch_a))
    {
        return 0.0f;
    }

    pitch_rad = imu->angle.pitch_a * CONTROL_CORE_DEG_TO_RAD;
    accel_g = imu->data.ax + sinf(pitch_rad);

    return SPEED_KALMAN_ACCEL_SIGN * accel_g * SPEED_KALMAN_ACCEL_G_TO_SPEED_UNIT;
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

static uint8 control_core_pick_up_check(const IMU_Data_t *imu)
{
    float pitch_deg;
    float roll_deg;
    float az_raw;
    float speed_val;

    if(0 == imu)
    {
        return 0;
    }

    pitch_deg = imu->angle.pitch_a;
    roll_deg = imu->angle.roll_a;
    az_raw = imu->data.az;
    speed_val = control_core_state.speed_average_filt;

    if(!isfinite(pitch_deg) || !isfinite(roll_deg) || !isfinite(az_raw))
    {
        return 0;
    }

    if((fabsf(pitch_deg) > 35.0f) || (fabsf(roll_deg) > 35.0f))
    {
        control_core_reset_pick_up_state();
        return 1;
    }

    if(0 == control_pick_up_flag)
    {
        if(fabsf(speed_val) < 30.0f)
        {
            control_pick_up_c0++;
        }
        else
        {
            control_pick_up_c0 = 0;
        }

        if(control_pick_up_c0 > 10u)
        {
            control_pick_up_flag = 1;
            control_pick_up_c0 = 0;
        }
    }

    if(1 == control_pick_up_flag)
    {
        control_pick_up_c1++;
        if(control_pick_up_c1 > 200u)
        {
            control_pick_up_c1 = 0;
            control_pick_up_flag = 0;
        }

        if((az_raw > 26000.0f) &&
           (roll_deg > (-70.0f + CONTROL_TARGET_PITCH)) &&
           (roll_deg < (70.0f + CONTROL_TARGET_PITCH)))
        {
            control_pick_up_flag = 2;
            control_pick_up_c1 = 0;
        }
    }

    if(2 == control_pick_up_flag)
    {
        control_pick_up_c2++;
        if(control_pick_up_c2 > 100u)
        {
            control_pick_up_c2 = 0;
            control_pick_up_flag = 0;
        }

        if(fabsf(speed_val) > 135.0f)
        {
            control_core_reset_pick_up_state();
            return 1;
        }
    }

    return 0;
}

void control_core_init(void)
{
    const Control_Menu_t *menu;

    control_menu_init();
    menu = control_menu_get_const();
    control_core_reset_balance_mode_defaults();

    control_core_state.pitch = 0.0f;
    control_core_state.pitch_gyro = 0.0f;
    control_core_state.roll = 0.0f;
    control_core_state.roll_gyro = 0.0f;
    control_core_state.yaw = 0.0f;
    control_core_state.yaw_gyro = 0.0f;
    control_core_state.left_speed_raw = 0;
    control_core_state.right_speed_raw = 0;
    control_core_state.speed_average_raw = 0.0f;
    control_core_state.speed_average_filt = 0.0f;
    control_core_state.speed_diff_raw = 0.0f;
    control_core_state.speed_accel_forward = 0.0f;
    control_core_state.speed_kalman_bias = 0.0f;
    control_core_state.target_pitch = CONTROL_TARGET_PITCH;
    control_core_state.target_pitch_gyro = 0.0f;
    control_core_state.target_speed = 0.0f;
    control_core_state.target_turn = 0.0f;
    control_core_state.target_yaw = 0.0f;
    control_core_state.curvature = 0.0f;
    control_core_target_turn_command = 0.0f;
    control_core_state.soft_limit = 0.0f;
    control_core_state.armed = 0;
    control_core_state.arm_delay_tick = 0;
    control_core_state.soft_start_tick = 0;
    control_core_state.control_ready = 0;
    control_core_state.control_fault = 0;
    control_core_state.bridge = 0;
    control_core_state.ramp = 0;
    control_core_state.hengduanroad = 0;
    control_core_state.n1 = 0;
    control_core_state.jump_flag = 0;
    control_core_state.speed_measurement_valid = 0;
    control_core_zero_outputs();
    control_core_reset_pick_up_state();

    control_pid_init(&control_pid_angle, &control_angle_pid_config);
    control_pid_init(&control_pid_gyro, &control_gyro_pid_config);
    control_pid_init(&control_pid_speed, &control_speed_pid_config);
    control_pid_init(&control_pid_turn, &control_turn_pid_config);
    control_pid_init(&control_pid_bridge_yaw, &control_bridge_yaw_pid_config);
    control_core_apply_pid_menu(&control_pid_angle,
                                &menu->pid[CONTROL_MENU_PID_ANGLE]);
    control_core_apply_pid_menu(&control_pid_gyro,
                                &menu->pid[CONTROL_MENU_PID_GYRO]);
    control_core_apply_pid_menu(&control_pid_speed,
                                &menu->pid[CONTROL_MENU_PID_SPEED]);
    control_core_apply_pid_menu(&control_pid_turn,
                                &menu->pid[CONTROL_MENU_PID_TURN]);
    control_core_apply_pid_menu(&control_pid_bridge_yaw,
                                &menu->pid[CONTROL_MENU_PID_BRIDGE_YAW]);
#if CONTROL_ENABLE_SPEED_KALMAN
    KalmanSpeed_Init(&control_speed_kalman,
                     CONTROL_CORE_DT_SEC,
                     SPEED_KALMAN_Q_V,
                     SPEED_KALMAN_Q_B,
                     SPEED_KALMAN_R_ENCODER);
#endif
    control_angle_loop_divider = 0;
    control_speed_loop_divider = 0;
    control_last_cal_done = 0;
    control_core_reset_filter_state();
}

void control_core_2ms_task(const IMU_Data_t *imu, int16 left_speed_raw, int16 right_speed_raw, uint8 speed_measurement_valid)
{
    uint8 speed_loop_ran = 0u;
#if !CONTROL_ENABLE_BALANCE_PID
    float angle_target;
    float angle_loop_out;
#endif
    const Control_Menu_t *menu = control_menu_get_const();
    const Control_Menu_PID_t *balance_pid = &menu->pid[CONTROL_MENU_PID_BALANCE];
#if CONTROL_ENABLE_SPEED_LOOP
    const Control_Menu_PID_t *speed_pid = &menu->pid[CONTROL_MENU_PID_SPEED];
#endif

    if(0 == imu)
    {
        control_core_state.control_ready = 0;
        control_core_state.control_fault = 1;
        control_core_reset_runtime_state();
        return;
    }

    control_core_apply_pid_menu(&control_pid_angle,
                                &menu->pid[CONTROL_MENU_PID_ANGLE]);
    control_core_apply_pid_menu(&control_pid_gyro,
                                &menu->pid[CONTROL_MENU_PID_GYRO]);
    control_core_apply_pid_menu(&control_pid_speed,
                                &menu->pid[CONTROL_MENU_PID_SPEED]);
    control_core_apply_pid_menu(&control_pid_turn,
                                &menu->pid[CONTROL_MENU_PID_TURN]);
    control_core_apply_pid_menu(&control_pid_bridge_yaw,
                                &menu->pid[CONTROL_MENU_PID_BRIDGE_YAW]);

    control_core_state.pitch = imu->angle.pitch_a;
    control_core_state.pitch_gyro = imu_adapter_get_pitch_gyro();
    control_core_state.roll = imu->angle.roll_a;
    control_core_state.roll_gyro = imu->data.gx_a;
    control_core_state.yaw = imu->angle.yaw_a;
    control_core_state.yaw_gyro = imu->data.gz_a;
    control_core_state.left_speed_raw = left_speed_raw;
    control_core_state.right_speed_raw = right_speed_raw;
    control_core_state.speed_average_raw = ((float)left_speed_raw + (float)right_speed_raw) * 0.5f;
    control_core_state.speed_diff_raw = (float)left_speed_raw - (float)right_speed_raw;
    control_core_state.speed_measurement_valid = speed_measurement_valid;
    control_core_state.speed_accel_forward = control_core_estimate_forward_accel(imu);
#if CONTROL_ENABLE_SPEED_KALMAN
    if(menu->features.speed_kalman_enable)
    {
        control_core_state.speed_average_filt =
            KalmanSpeed_Update(&control_speed_kalman,
                               control_core_state.speed_average_raw,
                               control_core_state.speed_accel_forward,
                               speed_measurement_valid);
        control_core_state.speed_kalman_bias = control_speed_kalman.estimated_bias;
    }
    else
    {
        control_core_state.speed_average_filt = control_core_state.speed_average_raw;
        control_core_state.speed_kalman_bias = 0.0f;
    }
#else
    control_core_state.speed_kalman_bias = 0.0f;
#endif
    control_core_state.bridge = control_balance_mode.bridge;
    control_core_state.ramp = control_balance_mode.ramp;
    control_core_state.hengduanroad = control_balance_mode.hengduanroad;
    control_core_state.n1 = control_balance_mode.n1;
    control_core_state.jump_flag = control_balance_mode.jump_flag;
    control_core_state.curvature = control_balance_mode.curvature;
    control_core_state.target_pitch =
        (control_balance_mode.bridge > 1u) ? CONTROL_BRIDGE_TARGET_PITCH :
                                             CONTROL_TARGET_PITCH;
    control_core_state.target_speed = control_core_select_target_speed();
    control_core_state.target_turn = control_core_calc_target_turn();
    control_core_state.target_yaw =
        control_balance_mode.bridge ? control_balance_mode.bridge_yaw_target :
                                      control_balance_mode.road_yaw_target;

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
        control_core_state.roll = imu->angle.roll_a;
        control_core_state.roll_gyro = imu->data.gx_a;
        control_core_state.yaw = imu->angle.yaw_a;
        control_core_state.yaw_gyro = imu->data.gz_a;
        control_core_state.left_speed_raw = left_speed_raw;
        control_core_state.right_speed_raw = right_speed_raw;
        control_core_state.speed_average_raw = ((float)left_speed_raw + (float)right_speed_raw) * 0.5f;
        control_core_state.speed_measurement_valid = speed_measurement_valid;
        control_core_state.speed_accel_forward = control_core_estimate_forward_accel(imu);
#if CONTROL_ENABLE_SPEED_KALMAN
        KalmanSpeed_Reset(&control_speed_kalman);
        if(menu->features.speed_kalman_enable)
        {
            control_core_state.speed_average_filt =
                KalmanSpeed_Update(&control_speed_kalman,
                                   control_core_state.speed_average_raw,
                                   control_core_state.speed_accel_forward,
                                   speed_measurement_valid);
            control_core_state.speed_kalman_bias = control_speed_kalman.estimated_bias;
        }
        else
        {
            control_core_state.speed_average_filt = control_core_state.speed_average_raw;
            control_core_state.speed_kalman_bias = 0.0f;
        }
#else
        control_core_state.speed_average_filt = control_core_state.speed_average_raw;
#endif
        control_core_state.speed_diff_raw = (float)left_speed_raw - (float)right_speed_raw;
        control_core_state.bridge = control_balance_mode.bridge;
        control_core_state.ramp = control_balance_mode.ramp;
        control_core_state.hengduanroad = control_balance_mode.hengduanroad;
        control_core_state.n1 = control_balance_mode.n1;
        control_core_state.jump_flag = control_balance_mode.jump_flag;
        control_core_state.curvature = control_balance_mode.curvature;
        control_core_state.target_pitch =
            (control_balance_mode.bridge > 1u) ? CONTROL_BRIDGE_TARGET_PITCH :
                                                 CONTROL_TARGET_PITCH;
        control_core_state.target_speed = control_core_select_target_speed();
        control_core_state.target_turn = control_core_calc_target_turn();
        control_core_state.target_yaw =
            control_balance_mode.bridge ? control_balance_mode.bridge_yaw_target :
                                          control_balance_mode.road_yaw_target;
    }

    if(menu->features.pick_up_detect_enable && control_core_pick_up_check(imu))
    {
        control_core_state.control_ready = 0;
        control_core_state.control_fault = 1;
        control_core_state.armed = 0;
        control_core_reset_runtime_state();
        control_core_state.pick_up_detected = 1;
        return;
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
    if(menu->features.speed_loop_enable)
    {
        float speed_output_limit = control_core_select_speed_output_limit(speed_pid);
        float speed_integral_limit = control_core_select_speed_integral_limit(speed_pid);

        if(!control_core_speed_integral_allowed())
        {
            control_core_reset_speed_integral();
        }

        control_speed_loop_divider++;
        if(control_speed_loop_divider >= CONTROL_CORE_SPEED_LOOP_PERIOD_TICKS)
        {
            control_speed_loop_divider = 0;
            speed_loop_ran = 1u;
#if !CONTROL_ENABLE_SPEED_KALMAN
            control_core_state.speed_average_filt =
                (SPEED_AVG_FILTER_KEEP * control_core_state.speed_average_filt) +
                (SPEED_AVG_FILTER_INPUT * control_core_state.speed_average_raw);
#endif
            control_core_state.speed_error =
                control_core_state.target_speed - control_core_state.speed_average_filt;
            control_core_state.speed_p =
                speed_pid->scale_kp * speed_pid->kp * control_core_state.speed_error;
            control_core_state.speed_d =
                speed_pid->scale_kd * speed_pid->kd *
                ((control_core_state.speed_error - control_core_state.speed_last_error) /
                 CONTROL_CORE_SPEED_DT_SEC);
            control_core_state.speed_last_error = control_core_state.speed_error;

            if((speed_pid->ki != 0.0f) && control_core_speed_integral_allowed())
            {
                control_core_state.speed_integral +=
                    control_core_state.speed_error * CONTROL_CORE_SPEED_DT_SEC;
                control_core_state.speed_integral =
                    control_core_limit_calc(control_core_state.speed_integral,
                                            speed_integral_limit);
            }
            else
            {
                control_core_reset_speed_integral();
            }

            control_core_state.speed_i =
                speed_pid->scale_ki * speed_pid->ki * control_core_state.speed_integral;
            control_core_state.speed_out =
                control_core_limit_calc(control_core_state.speed_p +
                                        control_core_state.speed_i +
                                        control_core_state.speed_d,
                                        speed_output_limit);
        }
    }
    else
    {
        control_speed_loop_divider = 0;
        control_core_state.speed_error = 0.0f;
        control_core_state.speed_last_error = 0.0f;
        control_core_state.speed_p = 0.0f;
        control_core_state.speed_d = 0.0f;
        control_core_reset_speed_integral();
        control_core_state.speed_out = 0.0f;
        control_pid_reset(&control_pid_speed);
    }
#else
    control_speed_loop_divider = 0;
    control_core_state.speed_error = 0.0f;
    control_core_state.speed_last_error = 0.0f;
    control_core_state.speed_p = 0.0f;
    control_core_state.speed_d = 0.0f;
    control_core_reset_speed_integral();
    control_core_state.speed_out = 0.0f;
    control_pid_reset(&control_pid_speed);
#endif

#if CONTROL_ENABLE_BALANCE_PID
    control_pid_reset(&control_pid_angle);
    control_pid_reset(&control_pid_gyro);
    control_core_state.target_pitch_gyro = 0.0f;
    control_core_state.pitch_error = control_core_state.target_pitch - control_core_state.pitch;
    control_core_state.angle_error = control_core_state.pitch_error;
    control_core_state.gyro_error = 0.0f - control_core_state.pitch_gyro;
#if CONTROL_ENABLE_GYRO_FILTER
    if(menu->features.gyro_filter_enable)
    {
        control_core_state.gyro_error = Control_Device_LPF(control_core_state.gyro_error,
                                                           &control_gyro_filter_buf,
                                                           &control_gyro_filter_param);
    }
#endif
    if((balance_pid->ki != 0.0f) && control_core_balance_integral_allowed())
    {
        control_core_state.balance_integral +=
            control_core_state.pitch_error * CONTROL_CORE_DT_SEC;
        control_core_state.balance_integral =
            control_core_limit_calc(control_core_state.balance_integral,
                                    balance_pid->integral_limit);
    }
    else
    {
        control_core_reset_balance_integral();
    }

    control_core_state.balance_p =
        balance_pid->scale_kp * balance_pid->kp * control_core_state.pitch_error;
    control_core_state.balance_i =
        balance_pid->scale_ki * balance_pid->ki * control_core_state.balance_integral;
    control_core_state.balance_d =
        balance_pid->scale_kd * balance_pid->kd * control_core_state.gyro_error;
    control_core_state.balance_out = control_core_limit_calc(control_core_state.balance_p +
                                                             control_core_state.balance_i +
                                                             control_core_state.balance_d,
                                                             balance_pid->output_limit);
#else
    angle_target = control_core_state.target_pitch;
    control_core_state.pitch_error = angle_target - control_core_state.pitch;
    control_core_state.angle_error = control_core_state.pitch_error;
    control_core_state.gyro_error = control_core_state.target_pitch_gyro - control_core_state.pitch_gyro;
    control_angle_loop_divider++;
    if(control_angle_loop_divider >= CONTROL_CORE_ANGLE_LOOP_PERIOD_TICKS)
    {
        control_angle_loop_divider = 0;
        angle_loop_out = control_pid_update(&control_pid_angle,
                                            angle_target,
                                            control_core_state.pitch,
                                            control_core_state.pitch_gyro,
                                            1,
                                            CONTROL_CORE_DT_SEC *
                                            (float)CONTROL_CORE_ANGLE_LOOP_PERIOD_TICKS);
        control_core_state.target_pitch_gyro = angle_loop_out;
    }

    control_core_state.balance_out = control_pid_update(&control_pid_gyro,
                                                        control_core_state.target_pitch_gyro,
                                                        control_core_state.pitch_gyro,
                                                        0.0f,
                                                        0,
                                                        CONTROL_CORE_DT_SEC);
    control_core_state.balance_p = control_pid_angle.output;
    control_core_state.balance_i = control_pid_gyro.integral;
    control_core_state.balance_d = control_pid_gyro.output -
                                   control_pid_angle.output -
                                   control_core_state.balance_i;
#endif

#if CONTROL_ENABLE_TURN_LOOP
    if(menu->features.turn_loop_enable)
    {
        if(control_balance_mode.hengduanroad)
        {
            control_core_state.yaw_error =
                control_core_state.target_yaw - control_core_state.yaw;
            control_core_state.yaw_out =
                control_pid_update(&control_pid_bridge_yaw,
                                   control_core_state.target_yaw,
                                   control_core_state.yaw,
                                   -imu->data.gz_a,
                                   1,
                                   CONTROL_CORE_DT_SEC);
            control_core_state.turn_out = control_core_state.yaw_out;
            control_pid_reset(&control_pid_turn);
        }
        else
        {
            control_core_state.yaw_error = 0.0f;
            control_core_state.yaw_out = 0.0f;
            control_core_state.turn_out =
                control_pid_update(&control_pid_turn,
                                   control_core_state.target_turn,
                                   -imu->data.gz_a,
                                   0.0f,
                                   0,
                                   CONTROL_CORE_DT_SEC);
            control_pid_reset(&control_pid_bridge_yaw);
        }
    }
    else
    {
        control_core_state.turn_out = 0.0f;
        control_core_state.yaw_error = 0.0f;
        control_core_state.yaw_out = 0.0f;
        control_pid_reset(&control_pid_turn);
        control_pid_reset(&control_pid_bridge_yaw);
    }
#else
    control_core_state.turn_out = 0.0f;
    control_core_state.yaw_error = 0.0f;
    control_core_state.yaw_out = 0.0f;
    control_pid_reset(&control_pid_turn);
    control_pid_reset(&control_pid_bridge_yaw);
#endif

    control_core_state.balance_sum = control_core_state.balance_out;
    control_core_state.balance_cmd_component =
        CONTROL_BALANCE_OUTPUT_SIGN * control_core_state.balance_out;
#if CONTROL_SPEED_OUTPUT_TO_MOTOR
    control_core_state.speed_cmd_component =
        CONTROL_BALANCE_OUTPUT_SIGN * control_core_state.speed_out;
#else
    control_core_state.speed_cmd_component = 0.0f;
#endif
    control_core_state.motor_cmd_sum = control_core_state.balance_cmd_component +
                                       control_core_state.speed_cmd_component;

#if CONTROL_ENABLE_TARGET_PITCH_MEASURE
    control_core_state.motor_left_calc = 0.0f;
    control_core_state.motor_right_calc = 0.0f;
    control_core_state.motor_left_last = 0.0f;
    control_core_state.motor_right_last = 0.0f;
    control_core_state.soft_limit = 0.0f;
#else
    if(control_core_state.armed)
    {
        float motor_cmd = control_core_limit_calc(control_core_state.motor_cmd_sum,
                                                  control_core_state.soft_limit);
        float smooth_rate = speed_loop_ran ? menu->tuning.motor_smooth_rate :
                                             (menu->tuning.motor_smooth_rate * 0.2f);
        motor_cmd = control_core_apply_motor_deadzone(motor_cmd);
        control_core_state.motor_left_calc = motor_cmd - control_core_state.turn_out;
        control_core_state.motor_right_calc = motor_cmd + control_core_state.turn_out;
        control_core_state.motor_left_calc =
            control_core_smooth_motor_output(control_core_state.motor_left_calc,
                                             control_core_state.motor_left_last,
                                             smooth_rate);
        control_core_state.motor_right_calc =
            control_core_smooth_motor_output(control_core_state.motor_right_calc,
                                             control_core_state.motor_right_last,
                                             smooth_rate);

        if(control_core_state.motor_left_calc > MOTOR_DUTY_LIMIT)
        {
            control_core_state.motor_left_calc = MOTOR_DUTY_LIMIT;
        }
        if(control_core_state.motor_left_calc < -MOTOR_DUTY_LIMIT)
        {
            control_core_state.motor_left_calc = -MOTOR_DUTY_LIMIT;
        }
        if(control_core_state.motor_right_calc > MOTOR_DUTY_LIMIT)
        {
            control_core_state.motor_right_calc = MOTOR_DUTY_LIMIT;
        }
        if(control_core_state.motor_right_calc < -MOTOR_DUTY_LIMIT)
        {
            control_core_state.motor_right_calc = -MOTOR_DUTY_LIMIT;
        }

        control_core_state.motor_left_last = control_core_state.motor_left_calc;
        control_core_state.motor_right_last = control_core_state.motor_right_calc;
    }
    else
    {
        control_core_state.motor_left_calc = 0.0f;
        control_core_state.motor_right_calc = 0.0f;
        control_core_state.motor_left_last = 0.0f;
        control_core_state.motor_right_last = 0.0f;
    }
#endif

    control_core_update_recent_stats();
}

void control_core_set_target_turn(float turn)
{
    if(!isfinite(turn))
    {
        return;
    }

    control_core_target_turn_command = turn;
    control_core_state.target_turn = control_core_calc_target_turn();
}

void control_core_set_target_speed(float speed)
{
    if(!isfinite(speed))
    {
        return;
    }

    control_balance_mode.target_speed = speed;
    control_core_state.target_speed = control_core_select_target_speed();
}

void control_core_set_balance_mode(const Control_Balance_Mode_t *mode)
{
    uint8 i;

    if(0 == mode)
    {
        control_core_reset_balance_mode_defaults();
        return;
    }

    control_balance_mode.bridge = mode->bridge;
    if(control_balance_mode.bridge > 4u)
    {
        control_balance_mode.bridge = 4u;
    }
    control_balance_mode.ramp = mode->ramp ? 1u : 0u;
    control_balance_mode.hengduanroad = mode->hengduanroad ? 1u : 0u;
    control_balance_mode.n1 = mode->n1 ? 1u : 0u;
    control_balance_mode.jump_flag = mode->jump_flag ? 1u : 0u;
    control_balance_mode.target_speed =
        control_core_finite_or_default(mode->target_speed,
                                       control_balance_mode.target_speed);
    control_balance_mode.target_turn =
        control_core_finite_or_default(mode->target_turn,
                                       control_balance_mode.target_turn);
    control_balance_mode.curvature =
        control_core_finite_or_default(mode->curvature,
                                       control_balance_mode.curvature);
    control_balance_mode.road_yaw_target =
        control_core_finite_or_default(mode->road_yaw_target,
                                       control_balance_mode.road_yaw_target);
    control_balance_mode.bridge_yaw_target =
        control_core_finite_or_default(mode->bridge_yaw_target,
                                       control_balance_mode.bridge_yaw_target);
    control_balance_mode.bridge_base_y =
        control_core_positive_or_default(mode->bridge_base_y, LEG_BRIDGE_BASE_Y);
    control_balance_mode.ramp_y =
        control_core_positive_or_default(mode->ramp_y, LEG_RAMP_Y);

    for(i = 0u; i < 4u; i++)
    {
        control_balance_mode.bridge_speed[i] =
            control_core_finite_or_default(mode->bridge_speed[i],
                                           control_balance_mode.bridge_speed[i]);
    }

    if(mode->jump_raise_end_ticks > LEG_JUMP_RAISE_START_TICKS)
    {
        control_balance_mode.jump_raise_end_ticks = mode->jump_raise_end_ticks;
    }
    else
    {
        control_balance_mode.jump_raise_end_ticks = LEG_JUMP_RAISE_END_TICKS;
    }
}

const Control_Balance_Mode_t *control_core_get_balance_mode(void)
{
    return &control_balance_mode;
}

const Control_Core_State_t *control_core_get_state(void)
{
    return &control_core_state;
}
