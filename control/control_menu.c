/*
 * control_menu.c - 控制功能集中菜单实现
 *
 * 本文件保存一份全局 Control_Menu_t 配置。它不是新的控制算法，
 * 而是把散落在控制模块里的“参数”和“功能开关”集中到一个入口：
 *
 * - control_core.c 读取速度环、转向环、滤波、捡起/倒地检测、电机输出等开关。
 * - control_pid.c 读取非线性 PID、自适应 KP、导数中值滤波、自适应 KD、模糊 KD 开关。
 * - imu_adapter.c 读取互补滤波/EKF/Mahony 姿态解算模式。
 *
 * 默认值策略：
 * - 编译宏来自 control_config.h，决定某个功能是否编译进固件。
 * - 本菜单默认值尽量跟随原有宏和原有参数，保证不使用菜单时行为不突变。
 * - 上层菜单/UI/串口调参可以调用 setter 在线修改这些运行时值。
 */

#include "control_menu.h"

#include "control_config.h"
#include "control_menu_user_config.h"

#include <math.h>

/* 全局菜单实例。静态保存，避免外部直接定义多份配置。 */
static Control_Menu_t control_menu;
static uint8 control_menu_initialized = 0;

/* 把任意非 0 输入规范成 1，方便按键/串口传入开关值。 */
static uint8 control_menu_bool(uint8 value)
{
    return value ? 1u : 0u;
}

/* PID 参数允许为负，但必须是有限数；非法输入保持原值。 */
static float control_menu_finite_or_keep(float value, float current)
{
    if(!isfinite(value))
    {
        return current;
    }

    return value;
}

/* 限幅、积分限幅、复位阈值必须非负；非法输入保持原值。 */
static float control_menu_positive_or_keep(float value, float current)
{
    if(!isfinite(value) || (value < 0.0f))
    {
        return current;
    }

    return value;
}

static float control_menu_angle_or_keep(float value, float current)
{
    if(!isfinite(value))
    {
        return current;
    }

    if(value < 0.0f)
    {
        return 0.0f;
    }
    if(value > 180.0f)
    {
        return 180.0f;
    }

    return value;
}

static float control_menu_unit_or_keep(float value, float current)
{
    if(!isfinite(value))
    {
        return current;
    }

    if(value < 0.0f)
    {
        return 0.0f;
    }
    if(value > 1.0f)
    {
        return 1.0f;
    }

    return value;
}

static uint16 control_menu_u16_min_max(uint16 value, uint16 min_value, uint16 max_value)
{
    if(value < min_value)
    {
        return min_value;
    }
    if(value > max_value)
    {
        return max_value;
    }

    return value;
}

void control_menu_reset_defaults(void)
{
    /*
     * 功能开关默认跟随 control_config.h。
     * 注意：菜单只能关闭/打开已经编译进来的功能，不能替代编译宏本身。
     */
    control_menu.features.motor_output_enable = CONTROL_ENABLE_MOTOR_OUTPUT ? 1u : 0u;
    control_menu.features.speed_loop_enable = CONTROL_ENABLE_SPEED_LOOP ? 1u : 0u;
    control_menu.features.turn_loop_enable = CONTROL_ENABLE_TURN_LOOP ? 1u : 0u;
    control_menu.features.speed_kalman_enable = CONTROL_ENABLE_SPEED_KALMAN ? 1u : 0u;
    control_menu.features.gyro_filter_enable = CONTROL_ENABLE_GYRO_FILTER ? 1u : 0u;
    control_menu.features.pick_up_detect_enable = 1u;
    control_menu.features.leg_balance_enable = LEG_ENABLE_TARGET_UPDATE ? 1u : 0u;
    control_menu.features.pid_nonlinear_enable = CONTROL_PID_NONLINEAR_ENABLE ? 1u : 0u;
    control_menu.features.pid_adapt_kp_enable = CONTROL_PID_NONLINEAR_ENABLE ? 1u : 0u;
    control_menu.features.pid_deriv_median_enable = CONTROL_PID_DERIV_MEDIAN_ENABLE ? 1u : 0u;
    control_menu.features.pid_adapt_kd_enable = CONTROL_PID_ADAPT_KD_ENABLE ? 1u : 0u;
    control_menu.features.pid_fuzzy_kd_enable = CONTROL_PID_FUZZY_KD_ENABLE ? 1u : 0u;

    /* 姿态模式默认保持和原来的编译宏选择一致。 */
#if IMU_ADAPTER_USE_MAHONY_MODE
    control_menu.features.attitude_mode = CONTROL_MENU_ATTITUDE_MAHONY;
#elif IMU_ADAPTER_USE_QUATERNION_MODE
    control_menu.features.attitude_mode = CONTROL_MENU_ATTITUDE_EKF;
#else
    control_menu.features.attitude_mode = CONTROL_MENU_ATTITUDE_COMPLEMENTARY;
#endif

    /* 直立环 PID 默认值：来自 control_config.h 的原始宏。 */
    control_menu.pid[CONTROL_MENU_PID_BALANCE].kp = BALANCE_KP;
    control_menu.pid[CONTROL_MENU_PID_BALANCE].ki = BALANCE_KI;
    control_menu.pid[CONTROL_MENU_PID_BALANCE].kd = BALANCE_KD;
    control_menu.pid[CONTROL_MENU_PID_BALANCE].scale_kp = 1.0f;
    control_menu.pid[CONTROL_MENU_PID_BALANCE].scale_ki = 1.0f;
    control_menu.pid[CONTROL_MENU_PID_BALANCE].scale_kd = 1.0f;
    control_menu.pid[CONTROL_MENU_PID_BALANCE].output_limit = BALANCE_OUTPUT_LIMIT;
    control_menu.pid[CONTROL_MENU_PID_BALANCE].integral_limit = BALANCE_INTEGRAL_LIMIT;
    control_menu.pid[CONTROL_MENU_PID_BALANCE].integral_reset_error_abs =
        BALANCE_INTEGRAL_RESET_PITCH_ERROR_ABS;

    /* 速度环 PID 默认值：来自 control_config.h 的原始宏。 */
    control_menu.pid[CONTROL_MENU_PID_SPEED].kp = SPEED_KP;
    control_menu.pid[CONTROL_MENU_PID_SPEED].ki = SPEED_KI;
    control_menu.pid[CONTROL_MENU_PID_SPEED].kd = SPEED_KD;
    control_menu.pid[CONTROL_MENU_PID_SPEED].scale_kp = 1.0f;
    control_menu.pid[CONTROL_MENU_PID_SPEED].scale_ki = 1.0f;
    control_menu.pid[CONTROL_MENU_PID_SPEED].scale_kd = 1.0f;
    control_menu.pid[CONTROL_MENU_PID_SPEED].output_limit = SPEED_OUTPUT_LIMIT;
    control_menu.pid[CONTROL_MENU_PID_SPEED].integral_limit = SPEED_INTEGRAL_LIMIT;
    control_menu.pid[CONTROL_MENU_PID_SPEED].integral_reset_error_abs =
        SPEED_INTEGRAL_RESET_PITCH_ERROR_ABS;

    /* 串级控制里的角度环默认值：保持 control_core.c 之前的硬编码参数。 */
    control_menu.pid[CONTROL_MENU_PID_ANGLE].kp = 140.0f;
    control_menu.pid[CONTROL_MENU_PID_ANGLE].ki = 0.0f;
    control_menu.pid[CONTROL_MENU_PID_ANGLE].kd = 140.0f;
    control_menu.pid[CONTROL_MENU_PID_ANGLE].scale_kp = 0.1f;
    control_menu.pid[CONTROL_MENU_PID_ANGLE].scale_ki = 0.1f;
    control_menu.pid[CONTROL_MENU_PID_ANGLE].scale_kd = -0.01f;
    control_menu.pid[CONTROL_MENU_PID_ANGLE].output_limit = 1000.0f;
    control_menu.pid[CONTROL_MENU_PID_ANGLE].integral_limit = 20.0f;
    control_menu.pid[CONTROL_MENU_PID_ANGLE].integral_reset_error_abs = 0.0f;

    /* 串级控制里的角速度环默认值：保持 control_core.c 之前的硬编码参数。 */
    control_menu.pid[CONTROL_MENU_PID_GYRO].kp = 800.0f;
    control_menu.pid[CONTROL_MENU_PID_GYRO].ki = 50.0f;
    control_menu.pid[CONTROL_MENU_PID_GYRO].kd = 1200.0f;
    control_menu.pid[CONTROL_MENU_PID_GYRO].scale_kp = 0.01f;
    control_menu.pid[CONTROL_MENU_PID_GYRO].scale_ki = 0.01f;
    control_menu.pid[CONTROL_MENU_PID_GYRO].scale_kd = 0.01f;
    control_menu.pid[CONTROL_MENU_PID_GYRO].output_limit = 8000.0f;
    control_menu.pid[CONTROL_MENU_PID_GYRO].integral_limit = 8000.0f;
    control_menu.pid[CONTROL_MENU_PID_GYRO].integral_reset_error_abs = 0.0f;

    /* 转向环默认值：保持 control_core.c 之前的硬编码参数。 */
    control_menu.pid[CONTROL_MENU_PID_TURN].kp = 160.0f;
    control_menu.pid[CONTROL_MENU_PID_TURN].ki = 0.0f;
    control_menu.pid[CONTROL_MENU_PID_TURN].kd = 120.0f;
    control_menu.pid[CONTROL_MENU_PID_TURN].scale_kp = 0.1f;
    control_menu.pid[CONTROL_MENU_PID_TURN].scale_ki = 1.0f;
    control_menu.pid[CONTROL_MENU_PID_TURN].scale_kd = 0.1f;
    control_menu.pid[CONTROL_MENU_PID_TURN].output_limit = 7000.0f;
    control_menu.pid[CONTROL_MENU_PID_TURN].integral_limit = 8000.0f;
    control_menu.pid[CONTROL_MENU_PID_TURN].integral_reset_error_abs = 0.0f;

    /* 妗ラ潰/妯柇璺?yaw PID 榛樿鍊硷細瀵瑰簲 reference/PID.c Bridge_yaw_Controler銆?*/
    control_menu.pid[CONTROL_MENU_PID_BRIDGE_YAW].kp = 300.0f;
    control_menu.pid[CONTROL_MENU_PID_BRIDGE_YAW].ki = 0.0f;
    control_menu.pid[CONTROL_MENU_PID_BRIDGE_YAW].kd = 10.0f;
    control_menu.pid[CONTROL_MENU_PID_BRIDGE_YAW].scale_kp = 0.1f;
    control_menu.pid[CONTROL_MENU_PID_BRIDGE_YAW].scale_ki = 0.1f;
    control_menu.pid[CONTROL_MENU_PID_BRIDGE_YAW].scale_kd = -0.1f;
    control_menu.pid[CONTROL_MENU_PID_BRIDGE_YAW].output_limit = 6000.0f;
    control_menu.pid[CONTROL_MENU_PID_BRIDGE_YAW].integral_limit = 14.0f;
    control_menu.pid[CONTROL_MENU_PID_BRIDGE_YAW].integral_reset_error_abs = 0.0f;

    control_menu.servo_limit.left_front_min_deg = LEG_SERVO_LEFT_FRONT_MIN_DEG;
    control_menu.servo_limit.left_front_max_deg = LEG_SERVO_LEFT_FRONT_MAX_DEG;
    control_menu.servo_limit.left_rear_min_deg = LEG_SERVO_LEFT_REAR_MIN_DEG;
    control_menu.servo_limit.left_rear_max_deg = LEG_SERVO_LEFT_REAR_MAX_DEG;
    control_menu.servo_limit.right_front_min_deg = LEG_SERVO_RIGHT_FRONT_MIN_DEG;
    control_menu.servo_limit.right_front_max_deg = LEG_SERVO_RIGHT_FRONT_MAX_DEG;
    control_menu.servo_limit.right_rear_min_deg = LEG_SERVO_RIGHT_REAR_MIN_DEG;
    control_menu.servo_limit.right_rear_max_deg = LEG_SERVO_RIGHT_REAR_MAX_DEG;

    control_menu.tuning.motor_smooth_rate = CONTROL_MOTOR_SMOOTH_RATE;
    control_menu.tuning.lpf_bypass_samples = CONTROL_LPF_BYPASS_SAMPLES;
    control_menu.tuning.complementary_alpha = CONTROL_COMPLEMENTARY_ALPHA;
    control_menu.tuning.complementary_dt = CONTROL_COMPLEMENTARY_DT;
    control_menu.tuning.move_avg_buffer_size = CONTROL_MOVE_AVG_BUFFER_SIZE;
    control_menu.tuning.kalman_p0 = CONTROL_KALMAN_P0;
    control_menu.tuning.kalman_q = CONTROL_KALMAN_Q;
    control_menu.tuning.kalman_r = CONTROL_KALMAN_R;

    control_menu_initialized = 1u;
}

void control_menu_init(void)
{
    /* 允许多个模块重复调用，只有第一次会真正填充默认值。 */
    if(control_menu_initialized)
    {
        return;
    }

    control_menu_reset_defaults();
    control_menu_user_config_apply();
}

Control_Menu_t *control_menu_get(void)
{
    /* 给上层菜单/UI 批量读写使用。 */
    control_menu_init();
    return &control_menu;
}

const Control_Menu_t *control_menu_get_const(void)
{
    /* 给控制算法只读使用，避免算法侧误改配置。 */
    control_menu_init();
    return &control_menu;
}

void control_menu_set_feature(Control_Menu_FeatureId_t feature, uint8 enable)
{
    /* 统一开关入口：enable 非 0 即开启，0 即关闭。 */
    control_menu_init();
    enable = control_menu_bool(enable);

    switch(feature)
    {
        case CONTROL_MENU_FEATURE_MOTOR_OUTPUT:
        {
            control_menu.features.motor_output_enable = enable;
            break;
        }
        case CONTROL_MENU_FEATURE_SPEED_LOOP:
        {
            control_menu.features.speed_loop_enable = enable;
            break;
        }
        case CONTROL_MENU_FEATURE_TURN_LOOP:
        {
            control_menu.features.turn_loop_enable = enable;
            break;
        }
        case CONTROL_MENU_FEATURE_SPEED_KALMAN:
        {
            control_menu.features.speed_kalman_enable = enable;
            break;
        }
        case CONTROL_MENU_FEATURE_GYRO_FILTER:
        {
            control_menu.features.gyro_filter_enable = enable;
            break;
        }
        case CONTROL_MENU_FEATURE_PICK_UP_DETECT:
        {
            control_menu.features.pick_up_detect_enable = enable;
            break;
        }
        case CONTROL_MENU_FEATURE_LEG_BALANCE:
        {
            control_menu.features.leg_balance_enable = enable;
            break;
        }
        case CONTROL_MENU_FEATURE_PID_NONLINEAR:
        {
            control_menu.features.pid_nonlinear_enable = enable;
            break;
        }
        case CONTROL_MENU_FEATURE_PID_ADAPT_KP:
        {
            control_menu.features.pid_adapt_kp_enable = enable;
            break;
        }
        case CONTROL_MENU_FEATURE_PID_DERIV_MEDIAN:
        {
            control_menu.features.pid_deriv_median_enable = enable;
            break;
        }
        case CONTROL_MENU_FEATURE_PID_ADAPT_KD:
        {
            control_menu.features.pid_adapt_kd_enable = enable;
            break;
        }
        case CONTROL_MENU_FEATURE_PID_FUZZY_KD:
        {
            control_menu.features.pid_fuzzy_kd_enable = enable;
            break;
        }
        default:
        {
            break;
        }
    }
}

void control_menu_set_attitude_mode(Control_Menu_AttitudeMode_t mode)
{
    /* 姿态模式只接受枚举范围内的值，非法值直接忽略。 */
    control_menu_init();

    if(mode < CONTROL_MENU_ATTITUDE_COMPLEMENTARY)
    {
        return;
    }

    if(mode > CONTROL_MENU_ATTITUDE_MAHONY)
    {
        return;
    }

    control_menu.features.attitude_mode = mode;
}

void control_menu_set_pid_gain(Control_Menu_PID_Id_t pid_id, float kp, float ki, float kd)
{
    Control_Menu_PID_t *pid;

    /* 在线修改 PID 三个基础参数；NaN/Inf 会被忽略。 */
    control_menu_init();

    if(pid_id >= CONTROL_MENU_PID_COUNT)
    {
        return;
    }

    pid = &control_menu.pid[pid_id];
    pid->kp = control_menu_finite_or_keep(kp, pid->kp);
    pid->ki = control_menu_finite_or_keep(ki, pid->ki);
    pid->kd = control_menu_finite_or_keep(kd, pid->kd);
}

void control_menu_set_pid_limit(Control_Menu_PID_Id_t pid_id,
                                float output_limit,
                                float integral_limit,
                                float integral_reset_error_abs)
{
    Control_Menu_PID_t *pid;

    /* 在线修改输出限幅、积分限幅、积分复位阈值；非法值会保持原值。 */
    control_menu_init();

    if(pid_id >= CONTROL_MENU_PID_COUNT)
    {
        return;
    }

    pid = &control_menu.pid[pid_id];
    pid->output_limit = control_menu_positive_or_keep(output_limit, pid->output_limit);
    pid->integral_limit = control_menu_positive_or_keep(integral_limit, pid->integral_limit);
    pid->integral_reset_error_abs =
        control_menu_positive_or_keep(integral_reset_error_abs, pid->integral_reset_error_abs);
}

void control_menu_set_servo_limit(float left_front_min_deg,
                                  float left_front_max_deg,
                                  float left_rear_min_deg,
                                  float left_rear_max_deg,
                                  float right_front_min_deg,
                                  float right_front_max_deg,
                                  float right_rear_min_deg,
                                  float right_rear_max_deg)
{
    Control_Menu_Servo_Limit_t *limit;
    float temp;

    control_menu_init();
    limit = &control_menu.servo_limit;

    limit->left_front_min_deg =
        control_menu_angle_or_keep(left_front_min_deg, limit->left_front_min_deg);
    limit->left_front_max_deg =
        control_menu_angle_or_keep(left_front_max_deg, limit->left_front_max_deg);
    limit->left_rear_min_deg =
        control_menu_angle_or_keep(left_rear_min_deg, limit->left_rear_min_deg);
    limit->left_rear_max_deg =
        control_menu_angle_or_keep(left_rear_max_deg, limit->left_rear_max_deg);
    limit->right_front_min_deg =
        control_menu_angle_or_keep(right_front_min_deg, limit->right_front_min_deg);
    limit->right_front_max_deg =
        control_menu_angle_or_keep(right_front_max_deg, limit->right_front_max_deg);
    limit->right_rear_min_deg =
        control_menu_angle_or_keep(right_rear_min_deg, limit->right_rear_min_deg);
    limit->right_rear_max_deg =
        control_menu_angle_or_keep(right_rear_max_deg, limit->right_rear_max_deg);

    if(limit->left_front_min_deg > limit->left_front_max_deg)
    {
        temp = limit->left_front_min_deg;
        limit->left_front_min_deg = limit->left_front_max_deg;
        limit->left_front_max_deg = temp;
    }
    if(limit->left_rear_min_deg > limit->left_rear_max_deg)
    {
        temp = limit->left_rear_min_deg;
        limit->left_rear_min_deg = limit->left_rear_max_deg;
        limit->left_rear_max_deg = temp;
    }
    if(limit->right_front_min_deg > limit->right_front_max_deg)
    {
        temp = limit->right_front_min_deg;
        limit->right_front_min_deg = limit->right_front_max_deg;
        limit->right_front_max_deg = temp;
    }
    if(limit->right_rear_min_deg > limit->right_rear_max_deg)
    {
        temp = limit->right_rear_min_deg;
        limit->right_rear_min_deg = limit->right_rear_max_deg;
        limit->right_rear_max_deg = temp;
    }
}

void control_menu_set_tuning(float motor_smooth_rate,
                             uint16 lpf_bypass_samples,
                             float complementary_alpha,
                             float complementary_dt,
                             uint16 move_avg_buffer_size,
                             float kalman_p0,
                             float kalman_q,
                             float kalman_r)
{
    Control_Menu_Tuning_t *tuning;

    control_menu_init();
    tuning = &control_menu.tuning;

    tuning->motor_smooth_rate =
        control_menu_unit_or_keep(motor_smooth_rate, tuning->motor_smooth_rate);
    tuning->lpf_bypass_samples = lpf_bypass_samples;
    tuning->complementary_alpha =
        control_menu_unit_or_keep(complementary_alpha, tuning->complementary_alpha);
    tuning->complementary_dt =
        control_menu_positive_or_keep(complementary_dt, tuning->complementary_dt);
    tuning->move_avg_buffer_size =
        control_menu_u16_min_max(move_avg_buffer_size, 1u, 32u);
    tuning->kalman_p0 = control_menu_positive_or_keep(kalman_p0, tuning->kalman_p0);
    tuning->kalman_q = control_menu_positive_or_keep(kalman_q, tuning->kalman_q);
    tuning->kalman_r = control_menu_positive_or_keep(kalman_r, tuning->kalman_r);
}
