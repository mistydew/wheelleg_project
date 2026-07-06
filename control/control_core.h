#ifndef CONTROL_CORE_H
#define CONTROL_CORE_H

#include "control_types.h"

typedef struct
{
    uint8 bridge;
    uint8 ramp;
    uint8 hengduanroad;
    uint8 n1;
    uint8 jump_flag;
    float target_speed;
    float target_turn;
    float curvature;
    float road_yaw_target;
    float bridge_yaw_target;
    float bridge_base_y;
    float ramp_y;
    float bridge_speed[4];
    uint16 jump_raise_end_ticks;
} Control_Balance_Mode_t;

typedef struct
{
    float pitch;
    float pitch_gyro;
    float roll;
    float roll_gyro;
    float yaw;
    float yaw_gyro;
    int16 left_speed_raw;
    int16 right_speed_raw;
    float speed_average_raw;
    float speed_average_filt;
    float speed_diff_raw;
    float speed_accel_forward;
    float speed_kalman_bias;
    float target_pitch;
    float target_pitch_gyro;
    float target_speed;
    float target_turn;
    float target_yaw;
    float curvature;
    float pitch_error;
    float angle_error;
    float gyro_error;
    float yaw_error;
    float speed_error;
    float speed_integral;
    float speed_last_error;
    float speed_p;
    float speed_i;
    float speed_d;
    float balance_integral;
    float balance_p;
    float balance_i;
    float balance_d;
    float balance_out;
    float speed_out;
    float turn_out;
    float yaw_out;
    float balance_sum;
    float balance_cmd_component;
    float speed_cmd_component;
    float motor_cmd_sum;
    float motor_left_calc;
    float motor_right_calc;
    float motor_left_last;
    float motor_right_last;
    float motor_cmd_abs_max_recent;
    float pitch_abs_max_recent;
    float speed_abs_max_recent;
    float soft_limit;
    uint8 armed;
    uint8 bridge;
    uint8 ramp;
    uint8 hengduanroad;
    uint8 n1;
    uint8 jump_flag;
    uint8 speed_measurement_valid;
    uint32 arm_delay_tick;
    uint32 soft_start_tick;
    uint8 control_ready;
    uint8 control_fault;
    uint8 pick_up_detected;
} Control_Core_State_t;

extern Control_Core_State_t control_core_state;

void control_core_init(void);
void control_core_2ms_task(const IMU_Data_t *imu, int16 left_speed_raw, int16 right_speed_raw, uint8 speed_measurement_valid);
void control_core_set_balance_mode(const Control_Balance_Mode_t *mode);
const Control_Balance_Mode_t *control_core_get_balance_mode(void);
void control_core_set_target_speed(float speed);
void control_core_set_target_turn(float turn);
const Control_Core_State_t *control_core_get_state(void);

#endif
