#ifndef MAHONY_AHRS_H
#define MAHONY_AHRS_H

#include "zf_common_typedef.h"

#define MAHONY_TWO_KP                  (2.0f * 0.5f)
#define MAHONY_TWO_KI                  (2.0f * 0.0f)

typedef struct
{
    float q0;
    float q1;
    float q2;
    float q3;
    float integral_fbx;
    float integral_fby;
    float integral_fbz;
    float two_kp;
    float two_ki;
    float inv_sample_freq;
    float roll;
    float pitch;
    float yaw;
    uint8 angles_computed;
} MahonyAHRS_t;

void mahony_ahrs_init(MahonyAHRS_t *ahrs, float sample_freq_hz);
void mahony_ahrs_set_gains(MahonyAHRS_t *ahrs, float two_kp, float two_ki);
void mahony_ahrs_align(MahonyAHRS_t *ahrs,
                       float ax,
                       float ay,
                       float az,
                       float mx,
                       float my,
                       float mz);
void mahony_ahrs_update(MahonyAHRS_t *ahrs,
                        float gx,
                        float gy,
                        float gz,
                        float ax,
                        float ay,
                        float az,
                        float mx,
                        float my,
                        float mz);
void mahony_ahrs_update_imu(MahonyAHRS_t *ahrs,
                            float gx,
                            float gy,
                            float gz,
                            float ax,
                            float ay,
                            float az);
float mahony_ahrs_get_roll(MahonyAHRS_t *ahrs);
float mahony_ahrs_get_pitch(MahonyAHRS_t *ahrs);
float mahony_ahrs_get_yaw(MahonyAHRS_t *ahrs);
float mahony_ahrs_get_roll_rad(MahonyAHRS_t *ahrs);
float mahony_ahrs_get_pitch_rad(MahonyAHRS_t *ahrs);
float mahony_ahrs_get_yaw_rad(MahonyAHRS_t *ahrs);
void mahony_ahrs_reset(MahonyAHRS_t *ahrs);

#endif
