#ifndef IMU_ADAPTER_H
#define IMU_ADAPTER_H

#include "control_types.h"

extern IMU_Data_t imu_adapter_data;
extern volatile uint32 imu_irq_count;
extern volatile uint32 imu_update_count;
extern volatile uint32 imu_invalid_angle_count;
extern volatile uint32 imu_fallback_angle_count;
extern volatile uint32 imu_raw_poll_count;
extern volatile uint8 imu_mode_debug;
extern volatile uint8 imu_cal_done;
extern volatile uint32 imu_cal_sample_count;
extern volatile uint32 imu_cal_reject_count;
extern volatile uint8 imu_cal_static_ok;
extern float imu_pitch_acc;
extern float imu_roll_acc;
extern float imu_pitch_acc_zero;
extern float imu_roll_acc_zero;
extern float imu_pitch_gyro_raw;
extern float imu_pitch_gyro;
extern float imu_pitch_gyro_bias;
extern float imu_pitch_zero_offset;
extern float imu_roll_zero_offset;
extern float imu_pitch_fused;
extern float imu_acc_norm;
extern float imu_pitch_gyro_candidate;
extern float imu_roll_gyro_candidate;
extern float imu_last_valid_pitch;
extern float imu_last_valid_roll;
extern float imu_last_valid_yaw;

uint8 imu_adapter_init(void);
void imu_adapter_irq_hook(void);
void imu_adapter_update(void);
const IMU_Data_t *imu_adapter_get_data(void);
float imu_adapter_get_pitch_gyro(void);

#endif
