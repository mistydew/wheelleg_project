#include "control_filter.h"

#include <math.h>

#define M_PI_F                         (3.141592653589793f)
#define MOVE_AVERAGE_FILTER_MAX_SIZE   (32u)
#define KALMAN_FILTER_1D_P_MIN         (1.0e-6f)
#define KALMAN_FILTER_1D_DEFAULT_P     (0.02f)
#define KALMAN_FILTER_1D_DEFAULT_Q     (0.01f)
#define KALMAN_FILTER_1D_DEFAULT_R     (0.4f)

void Set_Cutoff_Frequency(float sample_frequent, float cutoff_frequent, Butter_Parameter *LPF)
{
    float fr;
    float ohm;
    float c;

    if((0 == LPF) || (sample_frequent <= 0.0f) || (cutoff_frequent <= 0.0f))
    {
        return;
    }

    fr = sample_frequent / cutoff_frequent;
    ohm = tanf(M_PI_F / fr);
    c = 1.0f + (2.0f * cosf(M_PI_F / 4.0f) * ohm) + (ohm * ohm);

    LPF->b[0] = ohm * ohm / c;
    LPF->b[1] = 2.0f * LPF->b[0];
    LPF->b[2] = LPF->b[0];
    LPF->a[0] = 1.0f;
    LPF->a[1] = 2.0f * (ohm * ohm - 1.0f) / c;
    LPF->a[2] = (1.0f - (2.0f * cosf(M_PI_F / 4.0f) * ohm) + (ohm * ohm)) / c;
}

void Control_Device_LPF_Init_Buffer(Butter_BufferData *buf, uint16 bypass_samples)
{
    uint8 i;

    if(0 == buf)
    {
        return;
    }

    for(i = 0u; i < 3u; i++)
    {
        buf->Input_Butter[i] = 0.0f;
        buf->Output_Butter[i] = 0.0f;
    }

    buf->bypass_count = 0u;
    buf->bypass_max = bypass_samples;
}

float Control_Device_LPF(float curr_input,
                         Butter_BufferData *Buffer,
                         const Butter_Parameter *Parameter)
{
    if((0 == Buffer) || (0 == Parameter))
    {
        return curr_input;
    }

    Buffer->Input_Butter[2] = curr_input;

    if(Buffer->bypass_count < Buffer->bypass_max)
    {
        Buffer->Output_Butter[2] = Buffer->Input_Butter[2];
        Buffer->bypass_count++;
    }
    else
    {
        Buffer->Output_Butter[2] =
            (Parameter->b[0] * Buffer->Input_Butter[2]) +
            (Parameter->b[1] * Buffer->Input_Butter[1]) +
            (Parameter->b[2] * Buffer->Input_Butter[0]) -
            (Parameter->a[1] * Buffer->Output_Butter[1]) -
            (Parameter->a[2] * Buffer->Output_Butter[0]);
    }

    Buffer->Input_Butter[0] = Buffer->Input_Butter[1];
    Buffer->Input_Butter[1] = Buffer->Input_Butter[2];
    Buffer->Output_Butter[0] = Buffer->Output_Butter[1];
    Buffer->Output_Butter[1] = Buffer->Output_Butter[2];

    return Buffer->Output_Butter[2];
}

void ComplementaryFilter_Init(ComplementaryFilter_t *f, float alpha, float dt)
{
    if(0 == f)
    {
        return;
    }

    if(!isfinite(alpha))
    {
        alpha = 0.0f;
    }
    if(alpha < 0.0f)
    {
        alpha = 0.0f;
    }
    if(alpha > 1.0f)
    {
        alpha = 1.0f;
    }

    f->angle = 0.0f;
    f->alpha = alpha;
    f->dt = dt;
}

float ComplementaryFilter_Update(ComplementaryFilter_t *f, float acc_angle, float gyro_rate)
{
    if(0 == f)
    {
        return 0.0f;
    }

    if(!isfinite(f->alpha))
    {
        f->alpha = 0.0f;
    }
    if(f->alpha < 0.0f)
    {
        f->alpha = 0.0f;
    }
    if(f->alpha > 1.0f)
    {
        f->alpha = 1.0f;
    }

    if(!isfinite(f->dt) || (f->dt <= 0.0f))
    {
        return acc_angle;
    }

    if(!isfinite(acc_angle))
    {
        acc_angle = f->angle;
    }
    if(!isfinite(gyro_rate))
    {
        gyro_rate = 0.0f;
    }

    f->angle = (f->alpha * acc_angle) +
               ((1.0f - f->alpha) * (f->angle + (gyro_rate * f->dt)));
    return f->angle;
}

void MoveAverageFilter_Init(MoveAverageFilter_t *f, uint16 buffer_size)
{
    uint8 i;

    if(0 == f)
    {
        return;
    }

    f->index = 0u;
    f->data_sum = 0.0f;
    f->data_average = 0.0f;

    if(buffer_size < 1u)
    {
        buffer_size = 1u;
    }
    if(buffer_size > MOVE_AVERAGE_FILTER_MAX_SIZE)
    {
        buffer_size = MOVE_AVERAGE_FILTER_MAX_SIZE;
    }
    f->buffer_size = buffer_size;

    for(i = 0u; i < MOVE_AVERAGE_FILTER_MAX_SIZE; i++)
    {
        f->data_buffer[i] = 0.0f;
    }
}

float MoveAverageFilter_Update(MoveAverageFilter_t *f, float new_data)
{
    if(0 == f)
    {
        return 0.0f;
    }

    if(0u == f->buffer_size)
    {
        return new_data;
    }
    if(f->buffer_size > MOVE_AVERAGE_FILTER_MAX_SIZE)
    {
        f->buffer_size = MOVE_AVERAGE_FILTER_MAX_SIZE;
    }
    if(f->index >= f->buffer_size)
    {
        f->index = 0u;
    }

    if(!isfinite(new_data))
    {
        return f->data_average;
    }

    f->data_sum = f->data_sum + new_data - f->data_buffer[f->index];
    f->data_average = f->data_sum / (float)f->buffer_size;
    f->data_buffer[f->index] = new_data;

    f->index++;
    if(f->index >= f->buffer_size)
    {
        f->index = 0u;
    }

    return f->data_average;
}

void KalmanFilter1D_Init(KalmanFilter1D_t *kf, float P0, float Q, float R)
{
    if(0 == kf)
    {
        return;
    }

    if(!isfinite(P0) || (P0 < KALMAN_FILTER_1D_P_MIN))
    {
        P0 = KALMAN_FILTER_1D_DEFAULT_P;
    }
    if(!isfinite(Q) || (Q < 0.0f))
    {
        Q = KALMAN_FILTER_1D_DEFAULT_Q;
    }
    if(!isfinite(R) || (R < KALMAN_FILTER_1D_P_MIN))
    {
        R = KALMAN_FILTER_1D_DEFAULT_R;
    }

    kf->P = P0;
    kf->G = 0.0f;
    kf->Q = Q;
    kf->R = R;
    kf->output = 0.0f;
    kf->initialized = 1u;
}

float KalmanFilter1D_Update(KalmanFilter1D_t *kf, float measurement)
{
    float denominator;

    if((0 == kf) || !kf->initialized)
    {
        return measurement;
    }

    if(!isfinite(measurement))
    {
        return kf->output;
    }
    if(!isfinite(kf->P) || (kf->P < KALMAN_FILTER_1D_P_MIN))
    {
        kf->P = KALMAN_FILTER_1D_P_MIN;
    }
    if(!isfinite(kf->Q) || (kf->Q < 0.0f))
    {
        kf->Q = 0.0f;
    }
    if(!isfinite(kf->R) || (kf->R < KALMAN_FILTER_1D_P_MIN))
    {
        kf->R = KALMAN_FILTER_1D_P_MIN;
    }
    if(!isfinite(kf->output))
    {
        kf->output = measurement;
    }

    kf->P = kf->P + kf->Q;
    if(kf->P < KALMAN_FILTER_1D_P_MIN)
    {
        kf->P = KALMAN_FILTER_1D_P_MIN;
    }

    denominator = kf->P + kf->R;
    if(!isfinite(denominator) || (denominator < KALMAN_FILTER_1D_P_MIN))
    {
        return kf->output;
    }

    kf->G = kf->P / denominator;
    if(!isfinite(kf->G))
    {
        kf->G = 0.0f;
    }

    kf->output = kf->output + (kf->G * (measurement - kf->output));
    kf->P = (1.0f - kf->G) * kf->P;
    if(!isfinite(kf->P) || (kf->P < KALMAN_FILTER_1D_P_MIN))
    {
        kf->P = KALMAN_FILTER_1D_P_MIN;
    }

    return kf->output;
}
