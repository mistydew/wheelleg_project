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
#define CONTROL_ENABLE_TURN_LOOP        (0)
#endif

#ifndef CONTROL_ENABLE_BALANCE_DEBUG_PD
#define CONTROL_ENABLE_BALANCE_DEBUG_PD (1)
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
#define CONTROL_CORE_SPEED_LOOP_PERIOD_TICKS (4u) // 8ms at 2ms task period
// Measure target pitch after the same power-on calibration posture; do not reuse it across different calibration poses.
// Current measured mechanical balance zero for this chassis. Do not auto-overwrite.
#define CONTROL_TARGET_PITCH            (-5.99f)
#define CONTROL_FAULT_PITCH_ABS         (30.0f)
#define CONTROL_MEASURE_FAULT_PITCH_ABS (70.0f)
#define CONTROL_PITCH_FAULT_DEG         (CONTROL_FAULT_PITCH_ABS)
#define BALANCE_KP                      (300.0f)
#define BALANCE_KD                      (26.0f)
#define BALANCE_OUTPUT_LIMIT            (1600.0f)
#define SPEED_KP                        (1.0f)
#define SPEED_KI                        (0.2f)
#define SPEED_OUTPUT_LIMIT              (150.0f)
#define SPEED_INTEGRAL_LIMIT            (80.0f)
#define SPEED_INTEGRAL_RESET_PITCH_ERROR_ABS (8.0f)
#define SPEED_AVG_FILTER_KEEP           (0.8f)
#define SPEED_AVG_FILTER_INPUT          (0.2f)
#define CONTROL_BALANCE_DEBUG_KP        (BALANCE_KP)
#define CONTROL_BALANCE_DEBUG_KD        (BALANCE_KD)
#define CONTROL_BALANCE_DEBUG_LIMIT     (BALANCE_OUTPUT_LIMIT)
#define CONTROL_BALANCE_OUTPUT_SIGN     (-1.0f)
#define CONTROL_ARM_DELAY_TICKS         (500u) // 1000ms at 2ms task period
#define CONTROL_SOFT_START_TICKS        (500u) // 1000ms at 2ms task period
#define CONTROL_MOTOR_DEADZONE          (20.0f)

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

#endif
