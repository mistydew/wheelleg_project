#ifndef CONTROL_FILTER_H
#define CONTROL_FILTER_H

#include "zf_common_typedef.h"

typedef struct
{
    float Input_Butter[3];
    float Output_Butter[3];
    uint16 bypass_count;
    uint16 bypass_max;
} Butter_BufferData;

typedef struct
{
    float a[3];
    float b[3];
} Butter_Parameter;

typedef struct
{
    float angle;
    float alpha;
    float dt;
} ComplementaryFilter_t;

typedef struct
{
    uint16 index;
    uint16 buffer_size;
    float data_buffer[32];
    float data_sum;
    float data_average;
} MoveAverageFilter_t;

typedef struct
{
    float P;
    float G;
    float Q;
    float R;
    float output;
    uint8 initialized;
} KalmanFilter1D_t;

void Set_Cutoff_Frequency(float sample_frequent, float cutoff_frequent, Butter_Parameter *LPF);
void Control_Device_LPF_Init_Buffer(Butter_BufferData *buf, uint16 bypass_samples);
float Control_Device_LPF(float curr_input,
                         Butter_BufferData *Buffer,
                         const Butter_Parameter *Parameter);
void ComplementaryFilter_Init(ComplementaryFilter_t *f, float alpha, float dt);
float ComplementaryFilter_Update(ComplementaryFilter_t *f, float acc_angle, float gyro_rate);
void MoveAverageFilter_Init(MoveAverageFilter_t *f, uint16 buffer_size);
float MoveAverageFilter_Update(MoveAverageFilter_t *f, float new_data);
void KalmanFilter1D_Init(KalmanFilter1D_t *kf, float P0, float Q, float R);
float KalmanFilter1D_Update(KalmanFilter1D_t *kf, float measurement);

#endif
