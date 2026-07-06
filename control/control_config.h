#ifndef CONTROL_CONFIG_H
#define CONTROL_CONFIG_H

#ifndef CONTROL_ENABLE_MOTOR_TEST
#define CONTROL_ENABLE_MOTOR_TEST       (0)
#endif

#ifndef CONTROL_ENABLE_MOTOR_OUTPUT
#define CONTROL_ENABLE_MOTOR_OUTPUT     (1)
#endif

#ifndef CONTROL_ENABLE_TARGET_PITCH_MEASURE
#define CONTROL_ENABLE_TARGET_PITCH_MEASURE (0)
#endif

#ifndef CONTROL_ENABLE_MOTOR_SIGN_TEST
#define CONTROL_ENABLE_MOTOR_SIGN_TEST  (0)
#endif

#ifndef CONTROL_ENABLE_SPEED_LOOP
#define CONTROL_ENABLE_SPEED_LOOP       (1)
#endif

#ifndef CONTROL_ENABLE_TURN_LOOP
#define CONTROL_ENABLE_TURN_LOOP        (1)
#endif

#ifndef CONTROL_ENABLE_BALANCE_PID
#define CONTROL_ENABLE_BALANCE_PID      (0)
#endif

#ifndef CONTROL_ENABLE_BALANCE_DEBUG_PD
#define CONTROL_ENABLE_BALANCE_DEBUG_PD (0)
#endif

#define CONTROL_MOTOR_TEST_DUTY         (300)
#define CONTROL_MOTOR_TEST_OUTPUT_MAX   (300)
#define CONTROL_MOTOR_SIGN_TEST_DUTY    (300)
#define CONTROL_MOTOR_SIGN_TEST_PHASE_TICKS (250u) // 500ms at 2ms task period
#define MOTOR_DUTY_LIMIT                (1600)
#define CONTROL_MOTOR_OUTPUT_LIMIT      (MOTOR_DUTY_LIMIT)

#define CONTROL_SPEED_REQ_PERIOD_TICKS  (5u)    // 10ms at 2ms task period
#define CONTROL_DEBUG_PRINT_DIV         (25u)   // 50ms at 2ms task period
#define CONTROL_RECENT_STATS_WINDOW_TICKS (500u) // 1000ms at 2ms task period
#define CONTROL_CORE_ANGLE_LOOP_PERIOD_TICKS (2u) // 4ms at 2ms task period
#define CONTROL_CORE_SPEED_LOOP_PERIOD_TICKS (4u) // 8ms at 2ms task period
// Measure target pitch after the same power-on calibration posture; do not reuse it across different calibration poses.
// Current measured mechanical balance zero for this chassis. Do not auto-overwrite.
#define CONTROL_TARGET_PITCH            (-5.99f)
#define CONTROL_BRIDGE_TARGET_PITCH     (0.0f)
#define CONTROL_FAULT_PITCH_ABS         (30.0f)
#define CONTROL_MEASURE_FAULT_PITCH_ABS (70.0f)
#define CONTROL_PITCH_FAULT_DEG         (CONTROL_FAULT_PITCH_ABS)
#define BALANCE_KP                      (300.0f)
#define BALANCE_KI                      (0.0f)
#define BALANCE_KD                      (26.0f)
#define BALANCE_OUTPUT_LIMIT            (1600.0f)
#define BALANCE_INTEGRAL_LIMIT          (200.0f)
#define BALANCE_INTEGRAL_RESET_PITCH_ERROR_ABS (8.0f)
#define SPEED_KP                        (1.0f)
#define SPEED_KI                        (0.2f)
#define SPEED_KD                        (0.0f)
#define SPEED_OUTPUT_LIMIT              (150.0f)
#define SPEED_INTEGRAL_LIMIT            (80.0f)
#define SPEED_INTEGRAL_RESET_PITCH_ERROR_ABS (8.0f)
#define CONTROL_TARGET_SPEED_DEFAULT    (0.0f)
#define CONTROL_BRIDGE_SPEED_STAGE1     (600.0f)
#define CONTROL_BRIDGE_SPEED_STAGE2     (200.0f)
#define CONTROL_BRIDGE_SPEED_STAGE3     (500.0f)
#define CONTROL_BRIDGE_SPEED_STAGE4     (500.0f)
#define CONTROL_SPEED_OUTPUT_LIMIT_NORMAL (80.0f)
#define CONTROL_SPEED_OUTPUT_LIMIT_BRIDGE (30.0f)
#define CONTROL_SPEED_OUTPUT_LIMIT_RAMP (20.0f)
#define CONTROL_SPEED_INTEGRAL_LIMIT_BRIDGE2 (50.0f)
#define CONTROL_SPEED_OUTPUT_TO_MOTOR   (0)
#define SPEED_AVG_FILTER_KEEP           (0.8f)
#define SPEED_AVG_FILTER_INPUT          (0.2f)

#ifndef CONTROL_ENABLE_SPEED_KALMAN
#define CONTROL_ENABLE_SPEED_KALMAN     (1)
#endif

#define SPEED_KALMAN_Q_V                (0.01f)
#define SPEED_KALMAN_Q_B                (0.0001f)
#define SPEED_KALMAN_R_ENCODER          (0.1f)
#define SPEED_KALMAN_ACCEL_G_TO_SPEED_UNIT (9.80665f)
#define SPEED_KALMAN_ACCEL_SIGN         (1.0f)

#define CONTROL_BALANCE_DEBUG_KP        (BALANCE_KP)
#define CONTROL_BALANCE_DEBUG_KD        (BALANCE_KD)
#define CONTROL_BALANCE_DEBUG_LIMIT     (BALANCE_OUTPUT_LIMIT)
#define CONTROL_BALANCE_OUTPUT_SIGN     (-1.0f)
#define CONTROL_ARM_DELAY_TICKS         (500u) // 1000ms at 2ms task period
#define CONTROL_SOFT_START_TICKS        (500u) // 1000ms at 2ms task period
#define CONTROL_MOTOR_DEADZONE          (20.0f)
#define CONTROL_MOTOR_SMOOTH_RATE       (0.25f)

#ifndef LEG_ENABLE_TARGET_UPDATE
#define LEG_ENABLE_TARGET_UPDATE        (1)
#endif

#ifndef LEG_ENABLE_SERVO_OUTPUT
#define LEG_ENABLE_SERVO_OUTPUT         (1)
#endif

#ifndef LEG_INIT_SERVO_PWM
#define LEG_INIT_SERVO_PWM              (1)
#endif

#ifndef LEG_DELAY_SERVO_PWM_INIT
#define LEG_DELAY_SERVO_PWM_INIT        (1)
#endif

// BDS300 signal lines are connected through the brushless motor port:
// A=P08_1, B=P08_2, DIR=P05_3, PWM=P05_2.
// Leg output mapping: PWM1=right rear, PWM2=right front, PWM3=left rear, PWM4=left front.
#define LEG_SERVO_PWM1_CHANNEL          (TCPWM_CH20_P08_1)
#define LEG_SERVO_PWM2_CHANNEL          (TCPWM_CH21_P08_2)
#define LEG_SERVO_PWM3_CHANNEL          (TCPWM_CH12_P05_3)
#define LEG_SERVO_PWM4_CHANNEL          (TCPWM_CH11_P05_2)

#define LEG_UPDATE_PERIOD_TICKS         (CONTROL_CORE_SPEED_LOOP_PERIOD_TICKS)
#define LEG_SERVO_FREQ_HZ               (300u)
#define LEG_SERVO_START_ANGLE_DEG       (90.0f)
#define LEG_SERVO_STEP_DEG              (2.0f)
#define LEG_SERVO_LEFT_FRONT_MIN_DEG    (0.0f)
#define LEG_SERVO_LEFT_FRONT_MAX_DEG    (180.0f)
#define LEG_SERVO_LEFT_REAR_MIN_DEG     (0.0f)
#define LEG_SERVO_LEFT_REAR_MAX_DEG     (180.0f)
#define LEG_SERVO_RIGHT_FRONT_MIN_DEG   (0.0f)
#define LEG_SERVO_RIGHT_FRONT_MAX_DEG   (180.0f)
#define LEG_SERVO_RIGHT_REAR_MIN_DEG    (0.0f)
#define LEG_SERVO_RIGHT_REAR_MAX_DEG    (180.0f)
#define LEG_ZERO_X                      (18.0f)
#define LEG_BASE_Y                      (40.0f)
#define LEG_BRIDGE_BASE_Y               (40.0f)
#define LEG_RAMP_Y                      (40.0f)
#define LEG_N1_Y                        (70.0f)
#define LEG_JUMP_Y                      (155.0f)
#define LEG_X_SMOOTH_NEW                (0.3f)
#define LEG_X_SMOOTH_OLD                (0.7f)
#define LEG_SPEED_TO_X_GAIN             (1.0f)
#define LEG_Y_MIN                       (40.0f)
#define LEG_Y_MAX                       (120.0f)
#define LEG_X_MIN                       (-20.0f)
#define LEG_X_MAX_NORMAL                (60.0f)
#define LEG_X_MAX_BRIDGE_N1             (95.0f)
#define LEG_JUMP_RAISE_START_TICKS      (3u)
#define LEG_JUMP_RAISE_END_TICKS        (30u)
#define LEG_JUMP_DONE_TICKS             (60u)
#define LEG_ROLL_EXPECT_DEG             (-0.34f)
#define LEG_ROLL_PID_DT_SEC             (0.008f)
#define LEG_ROLL_PID_BRIDGE_MIN         (2u)
#define LEG_ROLL_KP                     (1.8f)
#define LEG_ROLL_KI                     (0.0f)
#define LEG_ROLL_KD                     (0.0f)
#define LEG_ROLL_INTEGRAL_LIMIT         (20.0f)
#define LEG_ROLL_OUTPUT_LIMIT           (100.0f)

#define IMU_ADAPTER_DT_SEC              (0.002f)
#define IMU_CALIBRATION_SAMPLE_COUNT    (500u)
#define IMU_PITCH_FUSION_ALPHA          (0.98f)
#define IMU_CAL_GYRO_STILL_THRESHOLD_DPS (5.0f)
#define IMU_CAL_ACC_NORM_MIN            (0.75f)
#define IMU_CAL_ACC_NORM_MAX            (1.25f)

#ifndef IMU_ADAPTER_USE_QUATERNION_MODE
#define IMU_ADAPTER_USE_QUATERNION_MODE (0)
#endif

#define IMU_AXIS_X                      (0u)
#define IMU_AXIS_Y                      (1u)
#define IMU_AXIS_Z                      (2u)

#ifndef IMU_PITCH_SIGN
#define IMU_PITCH_SIGN                  (1.0f)
#endif

#ifndef IMU_ROLL_SIGN
#define IMU_ROLL_SIGN                   (1.0f)
#endif

#ifndef IMU_GYRO_PITCH_AXIS
#define IMU_GYRO_PITCH_AXIS             (IMU_AXIS_Y)
#endif

#ifndef IMU_GYRO_PITCH_SIGN
#define IMU_GYRO_PITCH_SIGN             (-1.0f)
#endif

#ifndef IMU_GYRO_ROLL_AXIS
#define IMU_GYRO_ROLL_AXIS              (IMU_AXIS_X)
#endif

#ifndef IMU_GYRO_ROLL_SIGN
#define IMU_GYRO_ROLL_SIGN              (1.0f)
#endif

#ifndef IMU_ADAPTER_USE_MAHONY_MODE
#define IMU_ADAPTER_USE_MAHONY_MODE    (0)
#endif

#define MAHONY_SAMPLE_FREQ_HZ          (500.0f)

#ifndef MAHONY_OVERRIDE_KP
#define MAHONY_OVERRIDE_KP             (0.0f)
#endif

#ifndef MAHONY_OVERRIDE_KI
#define MAHONY_OVERRIDE_KI             (0.0f)
#endif

#ifndef CONTROL_ENABLE_GYRO_FILTER
#define CONTROL_ENABLE_GYRO_FILTER     (1)
#endif

#ifndef CONTROL_ENABLE_ERROR_FILTER
#define CONTROL_ENABLE_ERROR_FILTER    (0)
#endif

#define CONTROL_GYRO_FILTER_CUTOFF_HZ  (120.0f)
#define CONTROL_ERROR_FILTER_CUTOFF_HZ (20.0f)
#define CONTROL_FILTER_SAMPLE_FREQ_HZ  (500.0f)
#define CONTROL_LPF_BYPASS_SAMPLES     (100u)
#define CONTROL_COMPLEMENTARY_ALPHA    (0.02f)
#define CONTROL_COMPLEMENTARY_DT       (0.005f)
#define CONTROL_MOVE_AVG_BUFFER_SIZE   (8u)
#define CONTROL_KALMAN_P0              (0.02f)
#define CONTROL_KALMAN_Q               (0.01f)
#define CONTROL_KALMAN_R               (0.4f)

#ifndef CONTROL_PID_NONLINEAR_ENABLE
#define CONTROL_PID_NONLINEAR_ENABLE   (1)
#endif

#ifndef CONTROL_PID_NL_KP_AMPLITUDE
#define CONTROL_PID_NL_KP_AMPLITUDE    (0.3f)
#endif

#ifndef CONTROL_PID_NL_KP_SENSITIVITY
#define CONTROL_PID_NL_KP_SENSITIVITY  (50.0f)
#endif

#ifndef CONTROL_PID_NL_KI_AMPLITUDE
#define CONTROL_PID_NL_KI_AMPLITUDE    (0.3f)
#endif

#ifndef CONTROL_PID_NL_KI_SENSITIVITY
#define CONTROL_PID_NL_KI_SENSITIVITY  (50.0f)
#endif

#ifndef CONTROL_PID_NL_KD_AMPLITUDE
#define CONTROL_PID_NL_KD_AMPLITUDE    (0.3f)
#endif

#ifndef CONTROL_PID_NL_KD_SENSITIVITY
#define CONTROL_PID_NL_KD_SENSITIVITY  (50.0f)
#endif

#ifndef CONTROL_PID_DERIV_MEDIAN_ENABLE
#define CONTROL_PID_DERIV_MEDIAN_ENABLE (1)
#endif

#ifndef CONTROL_PID_ADAPT_KD_ENABLE
#define CONTROL_PID_ADAPT_KD_ENABLE    (1)
#endif

#ifndef CONTROL_PID_ADAPT_KD_THRESHOLD
#define CONTROL_PID_ADAPT_KD_THRESHOLD (500.0f)
#endif

#ifndef CONTROL_PID_FUZZY_KD_ENABLE
#define CONTROL_PID_FUZZY_KD_ENABLE    (0)
#endif

#ifndef CONTROL_PID_FUZZY_KD_MAX
#define CONTROL_PID_FUZZY_KD_MAX       (160.0f)
#endif

#ifndef CONTROL_PID_FUZZY_KD_MIN
#define CONTROL_PID_FUZZY_KD_MIN       (70.0f)
#endif

#ifndef CONTROL_PID_FUZZY_KD_E_RANGE
#define CONTROL_PID_FUZZY_KD_E_RANGE   (120.0f)
#endif

#endif
