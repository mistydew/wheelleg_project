#include "kalman_filter.h"

#include <string.h>

uint16_t sizeof_float;
uint16_t sizeof_double;

#define Kalman_xhatSize (6u)
#define Kalman_uSize    (0u)
#define Kalman_zSize    (3u)

static uint8_t MeasurementMap_Temp[Kalman_zSize];
static float MeasurementDegree_Temp[Kalman_zSize];
static float MatR_DiagonalElements_Temp[Kalman_zSize];
static float StateMinVariance_Temp[Kalman_xhatSize];
static uint8_t temp_Temp[Kalman_zSize];

static float FilteredValue_Temp[Kalman_xhatSize];
static float MeasuredVector_Temp[Kalman_zSize];

static float xhat_data_Temp[Kalman_xhatSize];
static float xhatminus_data_Temp[Kalman_xhatSize];
static float z_data_Temp[Kalman_zSize];
static float P_data_Temp[Kalman_xhatSize * Kalman_xhatSize];
static float Pminus_data_Temp[Kalman_xhatSize * Kalman_xhatSize];
static float FT_data_Temp[Kalman_xhatSize * Kalman_xhatSize];
static float F_data_Temp[Kalman_xhatSize * Kalman_xhatSize];
static float HT_data_Temp[Kalman_xhatSize * Kalman_zSize];
static float H_data_Temp[Kalman_xhatSize * Kalman_zSize];
static float Q_data_Temp[Kalman_xhatSize * Kalman_xhatSize];
static float R_data_Temp[Kalman_zSize * Kalman_zSize];
static float K_data_Temp[Kalman_zSize * Kalman_xhatSize];
static float S_data_Temp[Kalman_xhatSize * Kalman_xhatSize];
static float temp_matrix_data_Temp[Kalman_xhatSize * Kalman_xhatSize];
static float temp_matrix_data1_Temp[Kalman_xhatSize * Kalman_xhatSize];
static float temp_vector_data_Temp[Kalman_xhatSize];
static float temp_vector_data1_Temp[Kalman_xhatSize];

static void H_K_R_Adjustment(KalmanFilter_t *kf);
static void Kalman_Filter_ClearBuffers(void);

void Kalman_Filter_Init(KalmanFilter_t *kf, uint8_t xhatSize, uint8_t uSize, uint8_t zSize)
{
    (void)xhatSize;
    (void)uSize;
    (void)zSize;

    sizeof_float = sizeof(float);
    sizeof_double = sizeof(double);

    Kalman_Filter_ClearBuffers();

    kf->xhatSize = Kalman_xhatSize;
    kf->uSize = Kalman_uSize;
    kf->zSize = Kalman_zSize;
    kf->UseAutoAdjustment = 0u;
    kf->MeasurementValidNum = 0u;

    kf->MeasurementMap = MeasurementMap_Temp;
    kf->MeasurementDegree = MeasurementDegree_Temp;
    kf->MatR_DiagonalElements = MatR_DiagonalElements_Temp;
    kf->StateMinVariance = StateMinVariance_Temp;
    kf->temp = temp_Temp;

    kf->FilteredValue = FilteredValue_Temp;
    kf->MeasuredVector = MeasuredVector_Temp;
    kf->ControlVector = NULL;

    kf->xhat_data = xhat_data_Temp;
    Matrix_Init(&kf->xhat, kf->xhatSize, 1u, kf->xhat_data);

    kf->xhatminus_data = xhatminus_data_Temp;
    Matrix_Init(&kf->xhatminus, kf->xhatSize, 1u, kf->xhatminus_data);

    kf->u_data = NULL;

    kf->z_data = z_data_Temp;
    Matrix_Init(&kf->z, kf->zSize, 1u, kf->z_data);

    kf->P_data = P_data_Temp;
    Matrix_Init(&kf->P, kf->xhatSize, kf->xhatSize, kf->P_data);

    kf->Pminus_data = Pminus_data_Temp;
    Matrix_Init(&kf->Pminus, kf->xhatSize, kf->xhatSize, kf->Pminus_data);

    kf->F_data = F_data_Temp;
    kf->FT_data = FT_data_Temp;
    Matrix_Init(&kf->F, kf->xhatSize, kf->xhatSize, kf->F_data);
    Matrix_Init(&kf->FT, kf->xhatSize, kf->xhatSize, kf->FT_data);

    kf->B_data = NULL;

    kf->H_data = H_data_Temp;
    kf->HT_data = HT_data_Temp;
    Matrix_Init(&kf->H, kf->zSize, kf->xhatSize, kf->H_data);
    Matrix_Init(&kf->HT, kf->xhatSize, kf->zSize, kf->HT_data);

    kf->Q_data = Q_data_Temp;
    Matrix_Init(&kf->Q, kf->xhatSize, kf->xhatSize, kf->Q_data);

    kf->R_data = R_data_Temp;
    Matrix_Init(&kf->R, kf->zSize, kf->zSize, kf->R_data);

    kf->K_data = K_data_Temp;
    Matrix_Init(&kf->K, kf->xhatSize, kf->zSize, kf->K_data);

    kf->S_data = S_data_Temp;
    kf->temp_matrix_data = temp_matrix_data_Temp;
    kf->temp_matrix_data1 = temp_matrix_data1_Temp;
    kf->temp_vector_data = temp_vector_data_Temp;
    kf->temp_vector_data1 = temp_vector_data1_Temp;

    Matrix_Init(&kf->S, kf->xhatSize, kf->xhatSize, kf->S_data);
    Matrix_Init(&kf->temp_matrix, kf->xhatSize, kf->xhatSize, kf->temp_matrix_data);
    Matrix_Init(&kf->temp_matrix1, kf->xhatSize, kf->xhatSize, kf->temp_matrix_data1);
    Matrix_Init(&kf->temp_vector, kf->xhatSize, 1u, kf->temp_vector_data);
    Matrix_Init(&kf->temp_vector1, kf->xhatSize, 1u, kf->temp_vector_data1);

    kf->SkipEq1 = 0u;
    kf->SkipEq2 = 0u;
    kf->SkipEq3 = 0u;
    kf->SkipEq4 = 0u;
    kf->SkipEq5 = 0u;
    kf->MatStatus = 0;

    kf->User_Func0_f = NULL;
    kf->User_Func1_f = NULL;
    kf->User_Func2_f = NULL;
    kf->User_Func3_f = NULL;
    kf->User_Func4_f = NULL;
    kf->User_Func5_f = NULL;
    kf->User_Func6_f = NULL;
}

void Kalman_Filter_Reset(KalmanFilter_t *kf, uint8_t xhatSize, uint8_t uSize, uint8_t zSize)
{
    memset(kf->MeasurementMap, 0, sizeof(uint8_t) * zSize);
    memset(kf->MeasurementDegree, 0, sizeof_float * zSize);
    memset(kf->MatR_DiagonalElements, 0, sizeof_float * zSize);
    memset(kf->StateMinVariance, 0, sizeof_float * xhatSize);
    memset(kf->temp, 0, sizeof(uint8_t) * zSize);

    memset(kf->FilteredValue, 0, sizeof_float * xhatSize);
    memset(kf->MeasuredVector, 0, sizeof_float * zSize);

    memset(kf->xhat_data, 0, sizeof_float * xhatSize);
    memset(kf->xhatminus_data, 0, sizeof_float * xhatSize);

    if(uSize != 0u)
    {
        memset(kf->u_data, 0, sizeof_float * uSize);
    }

    memset(kf->z_data, 0, sizeof_float * zSize);
    memset(kf->P_data, 0, sizeof_float * xhatSize * xhatSize);
    memset(kf->Pminus_data, 0, sizeof_float * xhatSize * xhatSize);
    memset(kf->F_data, 0, sizeof_float * xhatSize * xhatSize);
    memset(kf->FT_data, 0, sizeof_float * xhatSize * xhatSize);

    if(uSize != 0u)
    {
        memset(kf->B_data, 0, sizeof_float * xhatSize * uSize);
    }

    memset(kf->H_data, 0, sizeof_float * zSize * xhatSize);
    memset(kf->HT_data, 0, sizeof_float * xhatSize * zSize);
    memset(kf->Q_data, 0, sizeof_float * xhatSize * xhatSize);
    memset(kf->R_data, 0, sizeof_float * zSize * zSize);
    memset(kf->K_data, 0, sizeof_float * xhatSize * zSize);
    memset(kf->S_data, 0, sizeof_float * xhatSize * xhatSize);
    memset(kf->temp_matrix_data, 0, sizeof_float * xhatSize * xhatSize);
    memset(kf->temp_matrix_data1, 0, sizeof_float * xhatSize * xhatSize);
    memset(kf->temp_vector_data, 0, sizeof_float * xhatSize);
    memset(kf->temp_vector_data1, 0, sizeof_float * xhatSize);

    kf->MeasurementValidNum = 0u;
    kf->SkipEq1 = 0u;
    kf->SkipEq2 = 0u;
    kf->SkipEq3 = 0u;
    kf->SkipEq4 = 0u;
    kf->SkipEq5 = 0u;
    kf->MatStatus = 0;
}

void Kalman_Filter_Measure(KalmanFilter_t *kf)
{
    if(kf->UseAutoAdjustment != 0u)
    {
        H_K_R_Adjustment(kf);
    }
    else
    {
        memcpy(kf->z_data, kf->MeasuredVector, sizeof_float * kf->zSize);
        memset(kf->MeasuredVector, 0, sizeof_float * kf->zSize);
    }
}

void Kalman_Filter_xhatMinusUpdate(KalmanFilter_t *kf)
{
    if(!kf->SkipEq1)
    {
        kf->MatStatus = Matrix_Multiply(&kf->F, &kf->xhat, &kf->xhatminus);
    }
}

void Kalman_Filter_PminusUpdate(KalmanFilter_t *kf)
{
    if(!kf->SkipEq2)
    {
        kf->MatStatus = Matrix_Transpose(&kf->F, &kf->FT);
        kf->MatStatus = Matrix_Multiply(&kf->F, &kf->P, &kf->Pminus);
        kf->temp_matrix.numRows = kf->Pminus.numRows;
        kf->temp_matrix.numCols = kf->FT.numCols;
        kf->MatStatus = Matrix_Multiply(&kf->Pminus, &kf->FT, &kf->temp_matrix);
        kf->MatStatus = Matrix_Add(&kf->temp_matrix, &kf->Q, &kf->Pminus);
    }
}

void Kalman_Filter_SetK(KalmanFilter_t *kf)
{
    if(!kf->SkipEq3)
    {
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
        kf->temp_matrix.numRows = kf->Pminus.numRows;
        kf->temp_matrix.numCols = kf->HT.numCols;
        kf->MatStatus = Matrix_Multiply(&kf->Pminus, &kf->HT, &kf->temp_matrix);
        kf->MatStatus = Matrix_Multiply(&kf->temp_matrix, &kf->temp_matrix1, &kf->K);
    }
}

void Kalman_Filter_xhatUpdate(KalmanFilter_t *kf)
{
    if(!kf->SkipEq4)
    {
        kf->temp_vector.numRows = kf->H.numRows;
        kf->temp_vector.numCols = 1u;
        kf->MatStatus = Matrix_Multiply(&kf->H, &kf->xhatminus, &kf->temp_vector);
        kf->temp_vector1.numRows = kf->z.numRows;
        kf->temp_vector1.numCols = 1u;
        kf->MatStatus = Matrix_Subtract(&kf->z, &kf->temp_vector, &kf->temp_vector1);
        kf->temp_vector.numRows = kf->K.numRows;
        kf->temp_vector.numCols = 1u;
        kf->MatStatus = Matrix_Multiply(&kf->K, &kf->temp_vector1, &kf->temp_vector);
        kf->MatStatus = Matrix_Add(&kf->xhatminus, &kf->temp_vector, &kf->xhat);
    }
}

void Kalman_Filter_P_Update(KalmanFilter_t *kf)
{
    if(!kf->SkipEq5)
    {
        kf->temp_matrix.numRows = kf->K.numRows;
        kf->temp_matrix.numCols = kf->H.numCols;
        kf->temp_matrix1.numRows = kf->temp_matrix.numRows;
        kf->temp_matrix1.numCols = kf->Pminus.numCols;
        kf->MatStatus = Matrix_Multiply(&kf->K, &kf->H, &kf->temp_matrix);
        kf->MatStatus = Matrix_Multiply(&kf->temp_matrix, &kf->Pminus, &kf->temp_matrix1);
        kf->MatStatus = Matrix_Subtract(&kf->Pminus, &kf->temp_matrix1, &kf->P);
    }
}

float *Kalman_Filter_Update(KalmanFilter_t *kf)
{
    Kalman_Filter_Measure(kf);
    if(kf->User_Func0_f != NULL)
    {
        kf->User_Func0_f(kf);
    }

    Kalman_Filter_xhatMinusUpdate(kf);
    if(kf->User_Func1_f != NULL)
    {
        kf->User_Func1_f(kf);
    }

    Kalman_Filter_PminusUpdate(kf);
    if(kf->User_Func2_f != NULL)
    {
        kf->User_Func2_f(kf);
    }

    if((kf->MeasurementValidNum != 0u) || (kf->UseAutoAdjustment == 0u))
    {
        Kalman_Filter_SetK(kf);

        if(kf->User_Func3_f != NULL)
        {
            kf->User_Func3_f(kf);
        }

        Kalman_Filter_xhatUpdate(kf);

        if(kf->User_Func4_f != NULL)
        {
            kf->User_Func4_f(kf);
        }

        Kalman_Filter_P_Update(kf);
    }
    else
    {
        memcpy(kf->xhat_data, kf->xhatminus_data, sizeof_float * kf->xhatSize);
        memcpy(kf->P_data, kf->Pminus_data, sizeof_float * kf->xhatSize * kf->xhatSize);
    }

    if(kf->User_Func5_f != NULL)
    {
        kf->User_Func5_f(kf);
    }

    for(uint8_t i = 0u; i < kf->xhatSize; i++)
    {
        if(kf->P_data[(i * kf->xhatSize) + i] < kf->StateMinVariance[i])
        {
            kf->P_data[(i * kf->xhatSize) + i] = kf->StateMinVariance[i];
        }
    }

    memcpy(kf->FilteredValue, kf->xhat_data, sizeof_float * kf->xhatSize);

    if(kf->User_Func6_f != NULL)
    {
        kf->User_Func6_f(kf);
    }

    return kf->FilteredValue;
}

static void H_K_R_Adjustment(KalmanFilter_t *kf)
{
    kf->MeasurementValidNum = 0u;

    memcpy(kf->z_data, kf->MeasuredVector, sizeof_float * kf->zSize);
    memset(kf->MeasuredVector, 0, sizeof_float * kf->zSize);
    memset(kf->R_data, 0, sizeof_float * kf->zSize * kf->zSize);
    memset(kf->H_data, 0, sizeof_float * kf->xhatSize * kf->zSize);

    for(uint8_t i = 0u; i < kf->zSize; i++)
    {
        if(kf->z_data[i] != 0.0f)
        {
            kf->z_data[kf->MeasurementValidNum] = kf->z_data[i];
            kf->temp[kf->MeasurementValidNum] = i;
            kf->H_data[(kf->xhatSize * kf->MeasurementValidNum) + kf->MeasurementMap[i] - 1u] =
                kf->MeasurementDegree[i];
            kf->MeasurementValidNum++;
        }
    }

    for(uint8_t i = 0u; i < kf->MeasurementValidNum; i++)
    {
        kf->R_data[(i * kf->MeasurementValidNum) + i] = kf->MatR_DiagonalElements[kf->temp[i]];
    }

    kf->H.numRows = kf->MeasurementValidNum;
    kf->H.numCols = kf->xhatSize;
    kf->HT.numRows = kf->xhatSize;
    kf->HT.numCols = kf->MeasurementValidNum;
    kf->R.numRows = kf->MeasurementValidNum;
    kf->R.numCols = kf->MeasurementValidNum;
    kf->K.numRows = kf->xhatSize;
    kf->K.numCols = kf->MeasurementValidNum;
    kf->z.numRows = kf->MeasurementValidNum;
}

static void Kalman_Filter_ClearBuffers(void)
{
    memset(MeasurementMap_Temp, 0, sizeof(MeasurementMap_Temp));
    memset(MeasurementDegree_Temp, 0, sizeof(MeasurementDegree_Temp));
    memset(MatR_DiagonalElements_Temp, 0, sizeof(MatR_DiagonalElements_Temp));
    memset(StateMinVariance_Temp, 0, sizeof(StateMinVariance_Temp));
    memset(temp_Temp, 0, sizeof(temp_Temp));
    memset(FilteredValue_Temp, 0, sizeof(FilteredValue_Temp));
    memset(MeasuredVector_Temp, 0, sizeof(MeasuredVector_Temp));
    memset(xhat_data_Temp, 0, sizeof(xhat_data_Temp));
    memset(xhatminus_data_Temp, 0, sizeof(xhatminus_data_Temp));
    memset(z_data_Temp, 0, sizeof(z_data_Temp));
    memset(P_data_Temp, 0, sizeof(P_data_Temp));
    memset(Pminus_data_Temp, 0, sizeof(Pminus_data_Temp));
    memset(FT_data_Temp, 0, sizeof(FT_data_Temp));
    memset(F_data_Temp, 0, sizeof(F_data_Temp));
    memset(HT_data_Temp, 0, sizeof(HT_data_Temp));
    memset(H_data_Temp, 0, sizeof(H_data_Temp));
    memset(Q_data_Temp, 0, sizeof(Q_data_Temp));
    memset(R_data_Temp, 0, sizeof(R_data_Temp));
    memset(K_data_Temp, 0, sizeof(K_data_Temp));
    memset(S_data_Temp, 0, sizeof(S_data_Temp));
    memset(temp_matrix_data_Temp, 0, sizeof(temp_matrix_data_Temp));
    memset(temp_matrix_data1_Temp, 0, sizeof(temp_matrix_data1_Temp));
    memset(temp_vector_data_Temp, 0, sizeof(temp_vector_data_Temp));
    memset(temp_vector_data1_Temp, 0, sizeof(temp_vector_data1_Temp));
}
