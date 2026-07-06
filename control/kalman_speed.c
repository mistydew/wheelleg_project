#include "kalman_speed.h"

#include <string.h>

#define KALMAN_SPEED_P00_MIN    (1.0e-4f)
#define KALMAN_SPEED_P11_MIN    (1.0e-6f)
#define KALMAN_SPEED_S_MIN      (1.0e-9f)

static void KalmanSpeed_SetMatrices(KalmanSpeed_t *kf)
{
    kf->F_data[0] = 1.0f;
    kf->F_data[1] = -kf->dt;
    kf->F_data[2] = 0.0f;
    kf->F_data[3] = 1.0f;

    kf->B_data[0] = kf->dt;
    kf->B_data[1] = 0.0f;

    kf->H_data[0] = 1.0f;
    kf->H_data[1] = 0.0f;

    kf->Q_data[0] = kf->q_v;
    kf->Q_data[1] = 0.0f;
    kf->Q_data[2] = 0.0f;
    kf->Q_data[3] = kf->q_b;

    kf->R_data[0] = kf->r_encoder;

    kf->eye_data[0] = 1.0f;
    kf->eye_data[1] = 0.0f;
    kf->eye_data[2] = 0.0f;
    kf->eye_data[3] = 1.0f;
}

void KalmanSpeed_Init(KalmanSpeed_t *kf, float dt, float q_v, float q_b, float r_encoder)
{
    if(0 == kf)
    {
        return;
    }

    memset(kf, 0, sizeof(*kf));

    kf->dt = dt;
    kf->q_v = q_v;
    kf->q_b = q_b;
    kf->r_encoder = r_encoder;

    Matrix_Init(&kf->xhat, 2u, 1u, kf->xhat_data);
    Matrix_Init(&kf->xhatminus, 2u, 1u, kf->xhatminus_data);
    Matrix_Init(&kf->P, 2u, 2u, kf->P_data);
    Matrix_Init(&kf->Pminus, 2u, 2u, kf->Pminus_data);
    Matrix_Init(&kf->F, 2u, 2u, kf->F_data);
    Matrix_Init(&kf->FT, 2u, 2u, kf->FT_data);
    Matrix_Init(&kf->B, 2u, 1u, kf->B_data);
    Matrix_Init(&kf->H, 1u, 2u, kf->H_data);
    Matrix_Init(&kf->HT, 2u, 1u, kf->HT_data);
    Matrix_Init(&kf->Q, 2u, 2u, kf->Q_data);
    Matrix_Init(&kf->R, 1u, 1u, kf->R_data);
    Matrix_Init(&kf->K, 2u, 1u, kf->K_data);
    Matrix_Init(&kf->eye, 2u, 2u, kf->eye_data);
    Matrix_Init(&kf->temp_mat, 2u, 2u, kf->temp_mat_data);
    Matrix_Init(&kf->temp_mat1, 2u, 2u, kf->temp_mat1_data);
    Matrix_Init(&kf->temp_vec, 2u, 1u, kf->temp_vec_data);

    KalmanSpeed_SetMatrices(kf);
    KalmanSpeed_Reset(kf);
    kf->initialized = 1u;
}

void KalmanSpeed_Reset(KalmanSpeed_t *kf)
{
    if(0 == kf)
    {
        return;
    }

    memset(kf->xhat_data, 0, sizeof(kf->xhat_data));
    memset(kf->xhatminus_data, 0, sizeof(kf->xhatminus_data));
    memset(kf->Pminus_data, 0, sizeof(kf->Pminus_data));
    memset(kf->K_data, 0, sizeof(kf->K_data));
    memset(kf->temp_mat_data, 0, sizeof(kf->temp_mat_data));
    memset(kf->temp_mat1_data, 0, sizeof(kf->temp_mat1_data));
    memset(kf->temp_vec_data, 0, sizeof(kf->temp_vec_data));

    kf->P_data[0] = 100.0f;
    kf->P_data[1] = 0.0f;
    kf->P_data[2] = 0.0f;
    kf->P_data[3] = 10.0f;

    kf->filtered_speed = 0.0f;
    kf->estimated_bias = 0.0f;
    kf->raw_speed = 0.0f;
}

float KalmanSpeed_Update(KalmanSpeed_t *kf, float encoder_speed, float accel_forward, uint8_t measurement_valid)
{
    float innovation;
    float s;
    float inv_s;

    if((0 == kf) || (0u == kf->initialized))
    {
        return encoder_speed;
    }

    kf->raw_speed = encoder_speed;
    KalmanSpeed_SetMatrices(kf);

    (void)Matrix_Transpose(&kf->F, &kf->FT);

    (void)Matrix_Multiply(&kf->F, &kf->xhat, &kf->xhatminus);
    kf->xhatminus_data[0] += kf->B_data[0] * accel_forward;
    kf->xhatminus_data[1] += kf->B_data[1] * accel_forward;

    (void)Matrix_Multiply(&kf->F, &kf->P, &kf->temp_mat);
    (void)Matrix_Multiply(&kf->temp_mat, &kf->FT, &kf->Pminus);
    (void)Matrix_Add(&kf->Pminus, &kf->Q, &kf->Pminus);

    if(0u != measurement_valid)
    {
        s = kf->Pminus_data[0] + kf->R_data[0];
        if(s < KALMAN_SPEED_S_MIN)
        {
            s = KALMAN_SPEED_S_MIN;
        }
        inv_s = 1.0f / s;

        (void)Matrix_Transpose(&kf->H, &kf->HT);
        (void)Matrix_Multiply(&kf->Pminus, &kf->HT, &kf->K);
        kf->K_data[0] *= inv_s;
        kf->K_data[1] *= inv_s;

        innovation = encoder_speed - kf->xhatminus_data[0];
        kf->xhat_data[0] = kf->xhatminus_data[0] + (kf->K_data[0] * innovation);
        kf->xhat_data[1] = kf->xhatminus_data[1] + (kf->K_data[1] * innovation);

        (void)Matrix_Multiply(&kf->K, &kf->H, &kf->temp_mat);
        (void)Matrix_Subtract(&kf->eye, &kf->temp_mat, &kf->temp_mat1);
        (void)Matrix_Multiply(&kf->temp_mat1, &kf->Pminus, &kf->P);

        if(kf->P_data[0] < KALMAN_SPEED_P00_MIN)
        {
            kf->P_data[0] = KALMAN_SPEED_P00_MIN;
        }
        if(kf->P_data[3] < KALMAN_SPEED_P11_MIN)
        {
            kf->P_data[3] = KALMAN_SPEED_P11_MIN;
        }
    }
    else
    {
        memcpy(kf->xhat_data, kf->xhatminus_data, sizeof(kf->xhat_data));
        memcpy(kf->P_data, kf->Pminus_data, sizeof(kf->P_data));
    }

    kf->filtered_speed = kf->xhat_data[0];
    kf->estimated_bias = kf->xhat_data[1];

    return kf->filtered_speed;
}
