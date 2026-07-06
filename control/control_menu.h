/*
 * control_menu.h - 控制功能集中菜单说明书
 *
 * 这个模块相当于整车控制功能的“菜单面板”。上层可以在这里统一修改
 * PID 参数、PID 增强功能开关、姿态解算模式、速度环/转向环/滤波/倒地检测
 * 等运行时配置。
 *
 * 基本用法：
 * 1. 系统初始化时调用 control_menu_init()，也可以不手动调用，
 *    control_menu_get()/control_menu_get_const() 会自动初始化默认值。
 * 2. 打开/关闭功能：
 *      control_menu_set_feature(CONTROL_MENU_FEATURE_PID_FUZZY_KD, 1u);
 *      control_menu_set_feature(CONTROL_MENU_FEATURE_PICK_UP_DETECT, 0u);
 * 3. 切换姿态模式：
 *      control_menu_set_attitude_mode(CONTROL_MENU_ATTITUDE_MAHONY);
 * 4. 在线修改 PID 参数：
 *      control_menu_set_pid_gain(CONTROL_MENU_PID_BALANCE, kp, ki, kd);
 *      control_menu_set_pid_limit(CONTROL_MENU_PID_BALANCE, out_lim, i_lim, reset_err);
 *
 * 重要说明：
 * - control_config.h 里的宏仍然是“是否编译进固件”的总开关。
 * - 本菜单只负责“已经编译进来的功能”在运行时启用或关闭。
 * - control_core/control_pid/imu_adapter 会在周期任务中读取这个菜单并应用配置。
 * - 如果要把按键、屏幕、串口调参做成真正的 UI，只需要调用本文件提供的接口。
 */

#ifndef CONTROL_MENU_H
#define CONTROL_MENU_H

#include "zf_common_typedef.h"

/* 姿态解算模式：互补滤波最轻量，EKF/Mahony 需要对应源文件参与编译。 */
typedef enum
{
    CONTROL_MENU_ATTITUDE_COMPLEMENTARY = 0,
    CONTROL_MENU_ATTITUDE_EKF,
    CONTROL_MENU_ATTITUDE_MAHONY
} Control_Menu_AttitudeMode_t;

/* 可在线调整的 PID 组。 */
typedef enum
{
    CONTROL_MENU_PID_BALANCE = 0,
    CONTROL_MENU_PID_SPEED,
    CONTROL_MENU_PID_ANGLE,
    CONTROL_MENU_PID_GYRO,
    CONTROL_MENU_PID_TURN,
    CONTROL_MENU_PID_BRIDGE_YAW,
    CONTROL_MENU_PID_COUNT
} Control_Menu_PID_Id_t;

/* 可由菜单统一开关的功能项。 */
typedef enum
{
    CONTROL_MENU_FEATURE_MOTOR_OUTPUT = 0,
    CONTROL_MENU_FEATURE_SPEED_LOOP,
    CONTROL_MENU_FEATURE_TURN_LOOP,
    CONTROL_MENU_FEATURE_SPEED_KALMAN,
    CONTROL_MENU_FEATURE_GYRO_FILTER,
    CONTROL_MENU_FEATURE_PICK_UP_DETECT,
    CONTROL_MENU_FEATURE_LEG_BALANCE,
    CONTROL_MENU_FEATURE_PID_NONLINEAR,
    CONTROL_MENU_FEATURE_PID_ADAPT_KP,
    CONTROL_MENU_FEATURE_PID_DERIV_MEDIAN,
    CONTROL_MENU_FEATURE_PID_ADAPT_KD,
    CONTROL_MENU_FEATURE_PID_FUZZY_KD,
    CONTROL_MENU_FEATURE_COUNT
} Control_Menu_FeatureId_t;

/* 单组 PID 的在线参数。scale_* 用来保持原控制链路里的比例换算关系。 */
typedef struct
{
    float kp;
    float ki;
    float kd;
    float scale_kp;
    float scale_ki;
    float scale_kd;
    float output_limit;
    float integral_limit;
    float integral_reset_error_abs;
} Control_Menu_PID_t;

typedef struct
{
    float left_front_min_deg;
    float left_front_max_deg;
    float left_rear_min_deg;
    float left_rear_max_deg;
    float right_front_min_deg;
    float right_front_max_deg;
    float right_rear_min_deg;
    float right_rear_max_deg;
} Control_Menu_Servo_Limit_t;

typedef struct
{
    float motor_smooth_rate;
    uint16 lpf_bypass_samples;
    float complementary_alpha;
    float complementary_dt;
    uint16 move_avg_buffer_size;
    float kalman_p0;
    float kalman_q;
    float kalman_r;
} Control_Menu_Tuning_t;

/* 全局功能开关。uint8 字段统一使用 0=关闭，1=开启。 */
typedef struct
{
    uint8 motor_output_enable;
    uint8 speed_loop_enable;
    uint8 turn_loop_enable;
    uint8 speed_kalman_enable;
    uint8 gyro_filter_enable;
    uint8 pick_up_detect_enable;
    uint8 leg_balance_enable;
    uint8 pid_nonlinear_enable;
    uint8 pid_adapt_kp_enable;
    uint8 pid_deriv_median_enable;
    uint8 pid_adapt_kd_enable;
    uint8 pid_fuzzy_kd_enable;
    Control_Menu_AttitudeMode_t attitude_mode;
} Control_Menu_Features_t;

/* 整个菜单对象：features 管开关，pid[] 管各组 PID 参数。 */
typedef struct
{
    Control_Menu_Features_t features;
    Control_Menu_PID_t pid[CONTROL_MENU_PID_COUNT];
    Control_Menu_Servo_Limit_t servo_limit;
    Control_Menu_Tuning_t tuning;
} Control_Menu_t;

/* 初始化/恢复默认值。默认值来自 control_config.h 和当前控制代码里的原始参数。 */
void control_menu_init(void);
void control_menu_reset_defaults(void);

/* 获取菜单指针：需要外部 UI 批量修改时用 get，只读查看时用 get_const。 */
Control_Menu_t *control_menu_get(void);
const Control_Menu_t *control_menu_get_const(void);

/* 推荐给 UI/按键/串口菜单使用的安全 setter。非法值会被忽略或保持原值。 */
void control_menu_set_feature(Control_Menu_FeatureId_t feature, uint8 enable);
void control_menu_set_attitude_mode(Control_Menu_AttitudeMode_t mode);
void control_menu_set_pid_gain(Control_Menu_PID_Id_t pid_id, float kp, float ki, float kd);
void control_menu_set_pid_limit(Control_Menu_PID_Id_t pid_id,
                                float output_limit,
                                float integral_limit,
                                float integral_reset_error_abs);
void control_menu_set_servo_limit(float left_front_min_deg,
                                  float left_front_max_deg,
                                  float left_rear_min_deg,
                                  float left_rear_max_deg,
                                  float right_front_min_deg,
                                  float right_front_max_deg,
                                  float right_rear_min_deg,
                                  float right_rear_max_deg);
void control_menu_set_tuning(float motor_smooth_rate,
                             uint16 lpf_bypass_samples,
                             float complementary_alpha,
                             float complementary_dt,
                             uint16 move_avg_buffer_size,
                             float kalman_p0,
                             float kalman_q,
                             float kalman_r);

#endif
