#ifndef KALMAN_SPEED_H
#define KALMAN_SPEED_H

#include "ekf_platform.h"

typedef struct
{
    uint8_t initialized;

    float xhat_data[2];
    float xhatminus_data[2];
    float P_data[4];
    float Pminus_data[4];
    float F_data[4];
    float FT_data[4];
    float B_data[2];
    float H_data[2];
    float HT_data[2];
    float Q_data[4];
    float R_data[1];
    float K_data[2];
    float eye_data[4];
    float temp_mat_data[4];
    float temp_mat1_data[4];
    float temp_vec_data[2];

    mat xhat;
    mat xhatminus;
    mat P;
    mat Pminus;
    mat F;
    mat FT;
    mat B;
    mat H;
    mat HT;
    mat Q;
    mat R;
    mat K;
    mat eye;
    mat temp_mat;
    mat temp_mat1;
    mat temp_vec;

    float dt;
    float q_v;
    float q_b;
    float r_encoder;

    float filtered_speed;
    float estimated_bias;
    float raw_speed;
} KalmanSpeed_t;

void KalmanSpeed_Init(KalmanSpeed_t *kf, float dt, float q_v, float q_b, float r_encoder);
void KalmanSpeed_Reset(KalmanSpeed_t *kf);
float KalmanSpeed_Update(KalmanSpeed_t *kf, float encoder_speed, float accel_forward, uint8_t measurement_valid);

#endif
