#include "quaternion_ekf.h"

#include <string.h>

#define QEKF_RAD_TO_DEG (57.29577951308232f)

QEKF_INS_t QEKF_INS;
float chiSquare;
float ChiSquareTestThreshold;

static const float IMU_QuaternionEKF_F[36] =
{
    1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f
};

static const float IMU_QuaternionEKF_P_Const[36] =
{
    100000.0f, 0.1f, 0.1f, 0.1f, 0.1f, 0.1f,
    0.1f, 100000.0f, 0.1f, 0.1f, 0.1f, 0.1f,
    0.1f, 0.1f, 100000.0f, 0.1f, 0.1f, 0.1f,
    0.1f, 0.1f, 0.1f, 100000.0f, 0.1f, 0.1f,
    0.1f, 0.1f, 0.1f, 0.1f, 100.0f, 0.1f,
    0.1f, 0.1f, 0.1f, 0.1f, 0.1f, 100.0f
};

static float IMU_QuaternionEKF_P[36];
static float IMU_QuaternionEKF_K[18];
static float IMU_QuaternionEKF_H[18];

static float invSqrt(float x);
static float qekf_clampf(float value, float min_value, float max_value);
static uint8_t qekf_acc_norm_is_stable(float acc_norm);
static void IMU_QuaternionEKF_Observe(KalmanFilter_t *kf);
static void IMU_QuaternionEKF_F_Linearization_P_Fading(KalmanFilter_t *kf);
static void IMU_QuaternionEKF_SetH(KalmanFilter_t *kf);
static void IMU_QuaternionEKF_xhatUpdate(KalmanFilter_t *kf);

void IMU_QuaternionEKF_Init(float process_noise1, float process_noise2, float measure_noise, float lambda, float dt, float lpf)
{
    memset(&QEKF_INS, 0, sizeof(QEKF_INS));
    memcpy(IMU_QuaternionEKF_P, IMU_QuaternionEKF_P_Const, sizeof(IMU_QuaternionEKF_P));

    QEKF_INS.Initialized = 1u;
    QEKF_INS.Q1 = process_noise1;
    QEKF_INS.Q2 = process_noise2;
    QEKF_INS.R = measure_noise;
    QEKF_INS.ChiSquareTestThreshold = 1.0e-8f;
    QEKF_INS.dt = dt;
    QEKF_INS.accLPFcoef = lpf;

    if(lambda > 1.0f)
    {
        lambda = 1.0f;
    }
    QEKF_INS.lambda = lambda;

    Kalman_Filter_Init(&QEKF_INS.IMU_QuaternionEKF, 6u, 0u, 3u);
    Matrix_Init(&QEKF_INS.ChiSquare, 1u, 1u, QEKF_INS.ChiSquare_Data);

    QEKF_INS.IMU_QuaternionEKF.xhat_data[0] = 1.0f;
    QEKF_INS.IMU_QuaternionEKF.xhat_data[1] = 0.0f;
    QEKF_INS.IMU_QuaternionEKF.xhat_data[2] = 0.0f;
    QEKF_INS.IMU_QuaternionEKF.xhat_data[3] = 0.0f;

    QEKF_INS.IMU_QuaternionEKF.User_Func0_f = IMU_QuaternionEKF_Observe;
    QEKF_INS.IMU_QuaternionEKF.User_Func1_f = IMU_QuaternionEKF_F_Linearization_P_Fading;
    QEKF_INS.IMU_QuaternionEKF.User_Func2_f = IMU_QuaternionEKF_SetH;
    QEKF_INS.IMU_QuaternionEKF.User_Func3_f = IMU_QuaternionEKF_xhatUpdate;

    QEKF_INS.IMU_QuaternionEKF.SkipEq3 = 1u;
    QEKF_INS.IMU_QuaternionEKF.SkipEq4 = 1u;

    memcpy(QEKF_INS.IMU_QuaternionEKF.F_data, IMU_QuaternionEKF_F, sizeof(IMU_QuaternionEKF_F));
    memcpy(QEKF_INS.IMU_QuaternionEKF.P_data, IMU_QuaternionEKF_P, sizeof(IMU_QuaternionEKF_P));

    QEKF_INS.q[0] = 1.0f;
    ChiSquareTestThreshold = QEKF_INS.ChiSquareTestThreshold;
    chiSquare = 0.0f;
}

void IMU_QuaternionEKF_Reset(void)
{
    Kalman_Filter_Reset(&QEKF_INS.IMU_QuaternionEKF, 6u, 0u, 3u);
    memcpy(IMU_QuaternionEKF_P, IMU_QuaternionEKF_P_Const, sizeof(IMU_QuaternionEKF_P));

    QEKF_INS.ConvergeFlag = 0u;
    QEKF_INS.StableFlag = 0u;
    QEKF_INS.ErrorCount = 0u;
    QEKF_INS.UpdateCount = 0u;
    QEKF_INS.GyroBias[0] = 0.0f;
    QEKF_INS.GyroBias[1] = 0.0f;
    QEKF_INS.GyroBias[2] = 0.0f;
    QEKF_INS.Roll = 0.0f;
    QEKF_INS.Pitch = 0.0f;
    QEKF_INS.Yaw = 0.0f;
    QEKF_INS.YawTotalAngle = 0.0f;
    QEKF_INS.YawRoundCount = 0;
    QEKF_INS.YawAngleLast = 0.0f;

    QEKF_INS.IMU_QuaternionEKF.xhat_data[0] = 1.0f;
    QEKF_INS.IMU_QuaternionEKF.xhat_data[1] = 0.0f;
    QEKF_INS.IMU_QuaternionEKF.xhat_data[2] = 0.0f;
    QEKF_INS.IMU_QuaternionEKF.xhat_data[3] = 0.0f;

    QEKF_INS.IMU_QuaternionEKF.SkipEq3 = 1u;
    QEKF_INS.IMU_QuaternionEKF.SkipEq4 = 1u;

    memcpy(QEKF_INS.IMU_QuaternionEKF.F_data, IMU_QuaternionEKF_F, sizeof(IMU_QuaternionEKF_F));
    memcpy(QEKF_INS.IMU_QuaternionEKF.P_data, IMU_QuaternionEKF_P, sizeof(IMU_QuaternionEKF_P));

    QEKF_INS.q[0] = 1.0f;
    QEKF_INS.q[1] = 0.0f;
    QEKF_INS.q[2] = 0.0f;
    QEKF_INS.q[3] = 0.0f;
    chiSquare = 0.0f;
}

void IMU_QuaternionEKF_Update(float gx, float gy, float gz, float ax, float ay, float az)
{
    float halfgxdt;
    float halfgydt;
    float halfgzdt;
    float accelInvNorm;
    float accel_norm_sq;
    float gyro_norm_sq;
    float asinf_arg;

    if((QEKF_INS.Initialized == 0u) ||
       !isfinite(gx) || !isfinite(gy) || !isfinite(gz) ||
       !isfinite(ax) || !isfinite(ay) || !isfinite(az))
    {
        return;
    }

    accel_norm_sq = (ax * ax) + (ay * ay) + (az * az);
    if(accel_norm_sq <= 0.0f)
    {
        QEKF_INS.ErrorCount++;
        return;
    }

    QEKF_INS.Gyro[0] = gx - QEKF_INS.GyroBias[0];
    QEKF_INS.Gyro[1] = gy - QEKF_INS.GyroBias[1];
    QEKF_INS.Gyro[2] = gz - QEKF_INS.GyroBias[2];

    halfgxdt = 0.5f * QEKF_INS.Gyro[0] * QEKF_INS.dt;
    halfgydt = 0.5f * QEKF_INS.Gyro[1] * QEKF_INS.dt;
    halfgzdt = 0.5f * QEKF_INS.Gyro[2] * QEKF_INS.dt;

    memcpy(QEKF_INS.IMU_QuaternionEKF.F_data, IMU_QuaternionEKF_F, sizeof(IMU_QuaternionEKF_F));

    QEKF_INS.IMU_QuaternionEKF.F_data[1] = -halfgxdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[2] = -halfgydt;
    QEKF_INS.IMU_QuaternionEKF.F_data[3] = -halfgzdt;

    QEKF_INS.IMU_QuaternionEKF.F_data[6] = halfgxdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[8] = halfgzdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[9] = -halfgydt;

    QEKF_INS.IMU_QuaternionEKF.F_data[12] = halfgydt;
    QEKF_INS.IMU_QuaternionEKF.F_data[13] = -halfgzdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[15] = halfgxdt;

    QEKF_INS.IMU_QuaternionEKF.F_data[18] = halfgzdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[19] = halfgydt;
    QEKF_INS.IMU_QuaternionEKF.F_data[20] = -halfgxdt;

    QEKF_INS.Accel[0] = ax;
    QEKF_INS.Accel[1] = ay;
    QEKF_INS.Accel[2] = az;

    accelInvNorm = invSqrt(accel_norm_sq);
    QEKF_INS.accl_norm = sqrtf(accel_norm_sq);

    QEKF_INS.IMU_QuaternionEKF.MeasuredVector[0] = QEKF_INS.Accel[0] * accelInvNorm;
    QEKF_INS.IMU_QuaternionEKF.MeasuredVector[1] = QEKF_INS.Accel[1] * accelInvNorm;
    QEKF_INS.IMU_QuaternionEKF.MeasuredVector[2] = QEKF_INS.Accel[2] * accelInvNorm;

    gyro_norm_sq = (QEKF_INS.Gyro[0] * QEKF_INS.Gyro[0]) +
                   (QEKF_INS.Gyro[1] * QEKF_INS.Gyro[1]) +
                   (QEKF_INS.Gyro[2] * QEKF_INS.Gyro[2]);
    QEKF_INS.gyro_norm = sqrtf(gyro_norm_sq);

    if((QEKF_INS.gyro_norm < 0.3f) && qekf_acc_norm_is_stable(QEKF_INS.accl_norm))
    {
        QEKF_INS.StableFlag = 1u;
    }
    else
    {
        QEKF_INS.StableFlag = 0u;
    }

    QEKF_INS.IMU_QuaternionEKF.Q_data[0] = QEKF_INS.Q1 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[7] = QEKF_INS.Q1 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[14] = QEKF_INS.Q1 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[21] = QEKF_INS.Q1 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[28] = QEKF_INS.Q2 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[35] = QEKF_INS.Q2 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.R_data[0] = QEKF_INS.R;
    QEKF_INS.IMU_QuaternionEKF.R_data[4] = QEKF_INS.R;
    QEKF_INS.IMU_QuaternionEKF.R_data[8] = QEKF_INS.R;

    (void)Kalman_Filter_Update(&QEKF_INS.IMU_QuaternionEKF);

    QEKF_INS.q[0] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[0];
    QEKF_INS.q[1] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[1];
    QEKF_INS.q[2] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[2];
    QEKF_INS.q[3] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[3];

    QEKF_INS.Roll = QEKF_RAD_TO_DEG *
                    atan2f((QEKF_INS.q[0] * QEKF_INS.q[1]) + (QEKF_INS.q[2] * QEKF_INS.q[3]),
                           0.5f - (QEKF_INS.q[1] * QEKF_INS.q[1]) - (QEKF_INS.q[2] * QEKF_INS.q[2]));
    asinf_arg = -2.0f * ((QEKF_INS.q[1] * QEKF_INS.q[3]) - (QEKF_INS.q[0] * QEKF_INS.q[2]));
    QEKF_INS.Pitch = QEKF_RAD_TO_DEG * asinf(qekf_clampf(asinf_arg, -1.0f, 1.0f));
    QEKF_INS.Yaw = QEKF_RAD_TO_DEG *
                   atan2f((QEKF_INS.q[1] * QEKF_INS.q[2]) + (QEKF_INS.q[0] * QEKF_INS.q[3]),
                          0.5f - (QEKF_INS.q[2] * QEKF_INS.q[2]) - (QEKF_INS.q[3] * QEKF_INS.q[3]));

    QEKF_INS.GyroBias[0] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[4];
    QEKF_INS.GyroBias[1] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[5];
    QEKF_INS.GyroBias[2] = 0.0f;

    if((QEKF_INS.Yaw - QEKF_INS.YawAngleLast) > 180.0f)
    {
        QEKF_INS.YawRoundCount--;
    }
    else if((QEKF_INS.Yaw - QEKF_INS.YawAngleLast) < -180.0f)
    {
        QEKF_INS.YawRoundCount++;
    }

    QEKF_INS.YawTotalAngle = (360.0f * (float)QEKF_INS.YawRoundCount) + QEKF_INS.Yaw;
    QEKF_INS.YawAngleLast = QEKF_INS.Yaw;
    QEKF_INS.UpdateCount++;
    chiSquare = QEKF_INS.ChiSquare_Data[0];
}

static void IMU_QuaternionEKF_F_Linearization_P_Fading(KalmanFilter_t *kf)
{
    float q0;
    float q1;
    float q2;
    float q3;
    float qInvNorm;

    q0 = kf->xhatminus_data[0];
    q1 = kf->xhatminus_data[1];
    q2 = kf->xhatminus_data[2];
    q3 = kf->xhatminus_data[3];

    qInvNorm = invSqrt((q0 * q0) + (q1 * q1) + (q2 * q2) + (q3 * q3));
    if(qInvNorm <= 0.0f)
    {
        qInvNorm = 1.0f;
    }

    for(uint8_t i = 0u; i < 4u; i++)
    {
        kf->xhatminus_data[i] *= qInvNorm;
    }

    kf->F_data[4] = q1 * QEKF_INS.dt * 0.5f;
    kf->F_data[5] = q2 * QEKF_INS.dt * 0.5f;

    kf->F_data[10] = -q0 * QEKF_INS.dt * 0.5f;
    kf->F_data[11] = q3 * QEKF_INS.dt * 0.5f;

    kf->F_data[16] = -q3 * QEKF_INS.dt * 0.5f;
    kf->F_data[17] = -q0 * QEKF_INS.dt * 0.5f;

    kf->F_data[22] = q2 * QEKF_INS.dt * 0.5f;
    kf->F_data[23] = -q1 * QEKF_INS.dt * 0.5f;

    kf->P_data[28] /= QEKF_INS.lambda;
    kf->P_data[35] /= QEKF_INS.lambda;

    if(kf->P_data[28] > 10000.0f)
    {
        kf->P_data[28] = 10000.0f;
    }
    if(kf->P_data[35] > 10000.0f)
    {
        kf->P_data[35] = 10000.0f;
    }
}

static void IMU_QuaternionEKF_SetH(KalmanFilter_t *kf)
{
    float doubleq0;
    float doubleq1;
    float doubleq2;
    float doubleq3;

    doubleq0 = 2.0f * kf->xhatminus_data[0];
    doubleq1 = 2.0f * kf->xhatminus_data[1];
    doubleq2 = 2.0f * kf->xhatminus_data[2];
    doubleq3 = 2.0f * kf->xhatminus_data[3];

    memset(kf->H_data, 0, sizeof_float * kf->zSize * kf->xhatSize);

    kf->H_data[0] = -doubleq2;
    kf->H_data[1] = doubleq3;
    kf->H_data[2] = -doubleq0;
    kf->H_data[3] = doubleq1;

    kf->H_data[6] = doubleq1;
    kf->H_data[7] = doubleq0;
    kf->H_data[8] = doubleq3;
    kf->H_data[9] = doubleq2;

    kf->H_data[12] = doubleq0;
    kf->H_data[13] = -doubleq1;
    kf->H_data[14] = -doubleq2;
    kf->H_data[15] = doubleq3;
}

static void IMU_QuaternionEKF_xhatUpdate(KalmanFilter_t *kf)
{
    float q0;
    float q1;
    float q2;
    float q3;

    kf->MatStatus = Matrix_Transpose(&kf->H, &kf->HT);
    kf->temp_matrix.numRows = kf->H.numRows;
    kf->temp_matrix.numCols = kf->Pminus.numCols;
    kf->MatStatus = Matrix_Multiply(&kf->H, &kf->Pminus, &kf->temp_matrix);
    kf->temp_matrix1.numRows = kf->temp_matrix.numRows;
    kf->temp_matrix1.numCols = kf->HT.numCols;
    kf->MatStatus = Matrix_Multiply(&kf->temp_matrix, &kf->HT, &kf->temp_matrix1);
    kf->S.numRows = kf->R.numRows;
    kf->S.numCols = kf->R.numCols;
    kf->MatStatus = Matrix_Add(&kf->temp_matrix1, &kf->R, &kf->S);
    kf->MatStatus = Matrix_Inverse(&kf->S, &kf->temp_matrix1);

    q0 = kf->xhatminus_data[0];
    q1 = kf->xhatminus_data[1];
    q2 = kf->xhatminus_data[2];
    q3 = kf->xhatminus_data[3];

    kf->temp_vector.numRows = kf->H.numRows;
    kf->temp_vector.numCols = 1u;
    kf->temp_vector_data[0] = 2.0f * ((q1 * q3) - (q0 * q2));
    kf->temp_vector_data[1] = 2.0f * ((q0 * q1) + (q2 * q3));
    kf->temp_vector_data[2] = (q0 * q0) - (q1 * q1) - (q2 * q2) + (q3 * q3);

    for(uint8_t i = 0u; i < 3u; i++)
    {
        QEKF_INS.OrientationCosine[i] = arm_cos_f32(fabsf(kf->temp_vector_data[i]));
    }

    kf->temp_vector1.numRows = kf->z.numRows;
    kf->temp_vector1.numCols = 1u;
    kf->MatStatus = Matrix_Subtract(&kf->z, &kf->temp_vector, &kf->temp_vector1);

    kf->temp_matrix.numRows = kf->temp_vector1.numRows;
    kf->temp_matrix.numCols = 1u;
    kf->MatStatus = Matrix_Multiply(&kf->temp_matrix1, &kf->temp_vector1, &kf->temp_matrix);
    kf->temp_vector.numRows = 1u;
    kf->temp_vector.numCols = kf->temp_vector1.numRows;
    kf->MatStatus = Matrix_Transpose(&kf->temp_vector1, &kf->temp_vector);
    kf->MatStatus = Matrix_Multiply(&kf->temp_vector, &kf->temp_matrix, &QEKF_INS.ChiSquare);

    if(QEKF_INS.ChiSquare_Data[0] < (0.5f * QEKF_INS.ChiSquareTestThreshold))
    {
        QEKF_INS.ConvergeFlag = 1u;
    }

    if((QEKF_INS.ChiSquare_Data[0] > QEKF_INS.ChiSquareTestThreshold) && QEKF_INS.ConvergeFlag)
    {
        if(QEKF_INS.StableFlag)
        {
            QEKF_INS.ErrorCount++;
        }
        else
        {
            QEKF_INS.ErrorCount = 0u;
        }

        if(QEKF_INS.ErrorCount > 50u)
        {
            QEKF_INS.ConvergeFlag = 0u;
            kf->SkipEq5 = 0u;
        }
        else
        {
            memcpy(kf->xhat_data, kf->xhatminus_data, sizeof_float * kf->xhatSize);
            memcpy(kf->P_data, kf->Pminus_data, sizeof_float * kf->xhatSize * kf->xhatSize);
            kf->SkipEq5 = 1u;
            return;
        }
    }
    else
    {
        if((QEKF_INS.ChiSquare_Data[0] > (0.1f * QEKF_INS.ChiSquareTestThreshold)) &&
           QEKF_INS.ConvergeFlag)
        {
            QEKF_INS.AdaptiveGainScale =
                (QEKF_INS.ChiSquareTestThreshold - QEKF_INS.ChiSquare_Data[0]) /
                (0.9f * QEKF_INS.ChiSquareTestThreshold);
        }
        else
        {
            QEKF_INS.AdaptiveGainScale = 1.0f;
        }
        QEKF_INS.ErrorCount = 0u;
        kf->SkipEq5 = 0u;
    }

    kf->temp_matrix.numRows = kf->Pminus.numRows;
    kf->temp_matrix.numCols = kf->HT.numCols;
    kf->MatStatus = Matrix_Multiply(&kf->Pminus, &kf->HT, &kf->temp_matrix);
    kf->MatStatus = Matrix_Multiply(&kf->temp_matrix, &kf->temp_matrix1, &kf->K);

    for(uint8_t i = 0u; i < (kf->K.numRows * kf->K.numCols); i++)
    {
        kf->K_data[i] *= QEKF_INS.AdaptiveGainScale;
    }

    for(uint8_t i = 4u; i < 6u; i++)
    {
        for(uint8_t j = 0u; j < 3u; j++)
        {
            kf->K_data[(i * 3u) + j] *= QEKF_INS.OrientationCosine[i - 4u] * 0.636619783f;
        }
    }

    kf->temp_vector.numRows = kf->K.numRows;
    kf->temp_vector.numCols = 1u;
    kf->MatStatus = Matrix_Multiply(&kf->K, &kf->temp_vector1, &kf->temp_vector);

    if(QEKF_INS.ConvergeFlag)
    {
        for(uint8_t i = 4u; i < 6u; i++)
        {
            if(kf->temp_vector.pData[i] > (1.0e-2f * QEKF_INS.dt))
            {
                kf->temp_vector.pData[i] = 1.0e-2f * QEKF_INS.dt;
            }
            if(kf->temp_vector.pData[i] < (-1.0e-2f * QEKF_INS.dt))
            {
                kf->temp_vector.pData[i] = -1.0e-2f * QEKF_INS.dt;
            }
        }
    }

    kf->temp_vector.pData[3] = 0.0f;
    kf->MatStatus = Matrix_Add(&kf->xhatminus, &kf->temp_vector, &kf->xhat);
}

static void IMU_QuaternionEKF_Observe(KalmanFilter_t *kf)
{
    memcpy(IMU_QuaternionEKF_P, kf->P_data, sizeof(IMU_QuaternionEKF_P));
    memcpy(IMU_QuaternionEKF_K, kf->K_data, sizeof(IMU_QuaternionEKF_K));
    memcpy(IMU_QuaternionEKF_H, kf->H_data, sizeof(IMU_QuaternionEKF_H));
}

float Get_Pitch(void)
{
    return QEKF_INS.Pitch;
}

float Get_Roll(void)
{
    return QEKF_INS.Roll;
}

float Get_Yaw(void)
{
    return QEKF_INS.Yaw;
}

static float invSqrt(float x)
{
    if(x <= 0.0f)
    {
        return 0.0f;
    }

    return 1.0f / sqrtf(x);
}

static float qekf_clampf(float value, float min_value, float max_value)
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

static uint8_t qekf_acc_norm_is_stable(float acc_norm)
{
    return (uint8_t)(((acc_norm > 0.75f) && (acc_norm < 1.25f)) ||
                     ((acc_norm > 9.3f) && (acc_norm < 10.3f)));
}
