#include "imu_adapter.h"

#include "control_config.h"
#include "zf_device_imu660rc.h"

#include <math.h>

#define IMU_RAD_TO_DEG                  (57.29577951308232f)
#define IMU_FALLBACK_INVALID_LIMIT      (50u)
#define IMU_ACC_NORM_MIN                (0.001f)
#define IMU_MODE_DEBUG_RAW_POLLING      (0u)
#define IMU_MODE_DEBUG_QUATERNION       (1u)

IMU_Data_t imu_adapter_data;
volatile uint32 imu_irq_count = 0;
volatile uint32 imu_update_count = 0;
volatile uint32 imu_invalid_angle_count = 0;
volatile uint32 imu_fallback_angle_count = 0;
volatile uint32 imu_raw_poll_count = 0;
volatile uint8 imu_mode_debug = IMU_MODE_DEBUG_RAW_POLLING;
volatile uint8 imu_cal_done = 0;
volatile uint32 imu_cal_sample_count = 0;
volatile uint32 imu_cal_reject_count = 0;
volatile uint8 imu_cal_static_ok = 0;
float imu_pitch_acc = 0.0f;
float imu_roll_acc = 0.0f;
float imu_pitch_acc_zero = 0.0f;
float imu_roll_acc_zero = 0.0f;
float imu_pitch_gyro_raw = 0.0f;
float imu_pitch_gyro = 0.0f;
float imu_pitch_gyro_bias = 0.0f;
float imu_pitch_zero_offset = 0.0f;
float imu_roll_zero_offset = 0.0f;
float imu_pitch_fused = 0.0f;
float imu_acc_norm = 0.0f;
float imu_pitch_gyro_candidate = 0.0f;
float imu_roll_gyro_candidate = 0.0f;
float imu_last_valid_pitch = 0.0f;
float imu_last_valid_roll = 0.0f;
float imu_last_valid_yaw = 0.0f;

static uint32 imu_invalid_angle_streak = 0;
static float imu_cal_pitch_sum = 0.0f;
static float imu_cal_roll_sum = 0.0f;
static float imu_cal_pitch_gyro_sum = 0.0f;

static uint8 imu_angle_is_valid(float pitch, float roll, float yaw)
{
    return (uint8)(isfinite(pitch) && isfinite(roll) && isfinite(yaw));
}

static float imu_select_gyro_axis(float gx, float gy, float gz, uint8 axis)
{
    switch(axis)
    {
        case IMU_AXIS_X:
        {
            return gx;
        }
        case IMU_AXIS_Y:
        {
            return gy;
        }
        case IMU_AXIS_Z:
        {
            return gz;
        }
        default:
        {
            return 0.0f;
        }
    }
}

static uint8 imu_acc_angle_fallback(float ax, float ay, float az, float *pitch, float *roll)
{
    float ay_az_norm;

    if(!isfinite(ax) || !isfinite(ay) || !isfinite(az))
    {
        return 0;
    }

    ay_az_norm = sqrtf((ay * ay) + (az * az));
    if((fabsf(ax) + fabsf(ay) + fabsf(az)) < IMU_ACC_NORM_MIN)
    {
        return 0;
    }

    *pitch = atan2f(-ax, ay_az_norm) * IMU_RAD_TO_DEG;
    *roll = atan2f(ay, -az) * IMU_RAD_TO_DEG;
    *pitch *= IMU_PITCH_SIGN;
    *roll *= IMU_ROLL_SIGN;
    return 1;
}

static uint8 imu_is_static_for_calibration(float gx, float gy, float gz, float acc_norm)
{
    if(!isfinite(gx) || !isfinite(gy) || !isfinite(gz) || !isfinite(acc_norm))
    {
        return 0;
    }

    return (uint8)((fabsf(gx) < IMU_CAL_GYRO_STILL_THRESHOLD_DPS) &&
                   (fabsf(gy) < IMU_CAL_GYRO_STILL_THRESHOLD_DPS) &&
                   (fabsf(gz) < IMU_CAL_GYRO_STILL_THRESHOLD_DPS) &&
                   (acc_norm >= IMU_CAL_ACC_NORM_MIN) &&
                   (acc_norm <= IMU_CAL_ACC_NORM_MAX));
}

static void imu_reset_calibration(void)
{
    imu_cal_done = 0;
    imu_cal_sample_count = 0;
    imu_cal_reject_count = 0;
    imu_cal_static_ok = 0;
    imu_cal_pitch_sum = 0.0f;
    imu_cal_roll_sum = 0.0f;
    imu_cal_pitch_gyro_sum = 0.0f;
    imu_pitch_acc = 0.0f;
    imu_roll_acc = 0.0f;
    imu_pitch_acc_zero = 0.0f;
    imu_roll_acc_zero = 0.0f;
    imu_pitch_gyro_raw = 0.0f;
    imu_pitch_gyro = 0.0f;
    imu_pitch_gyro_bias = 0.0f;
    imu_pitch_zero_offset = 0.0f;
    imu_roll_zero_offset = 0.0f;
    imu_pitch_fused = 0.0f;
    imu_acc_norm = 0.0f;
}

static uint8 imu_apply_calibration(float pitch_acc,
                                   float roll_acc,
                                   float pitch_gyro_raw,
                                   float gx,
                                   float gy,
                                   float gz,
                                   float acc_norm)
{
    float sample_count_inv;

    if(imu_cal_done)
    {
        return 0;
    }

    imu_cal_static_ok = imu_is_static_for_calibration(gx, gy, gz, acc_norm);
    if(!imu_cal_static_ok)
    {
        imu_cal_reject_count++;
        return 0;
    }

    imu_cal_pitch_sum += pitch_acc;
    imu_cal_roll_sum += roll_acc;
    imu_cal_pitch_gyro_sum += pitch_gyro_raw;
    imu_cal_sample_count++;

    if(imu_cal_sample_count >= IMU_CALIBRATION_SAMPLE_COUNT)
    {
        sample_count_inv = 1.0f / (float)IMU_CALIBRATION_SAMPLE_COUNT;
        imu_pitch_zero_offset = imu_cal_pitch_sum * sample_count_inv;
        imu_roll_zero_offset = imu_cal_roll_sum * sample_count_inv;
        imu_pitch_gyro_bias = imu_cal_pitch_gyro_sum * sample_count_inv;
        imu_pitch_fused = 0.0f;
        imu_last_valid_pitch = 0.0f;
        imu_last_valid_roll = 0.0f;
        imu_last_valid_yaw = 0.0f;
        imu_pitch_acc_zero = 0.0f;
        imu_roll_acc_zero = 0.0f;
        imu_pitch_gyro = 0.0f;
        imu_adapter_data.angle.pitch_a = 0.0f;
        imu_adapter_data.angle.roll_a = 0.0f;
        imu_adapter_data.angle.yaw_a = 0.0f;
        imu_cal_done = 1;
        return 1;
    }

    return 0;
}

uint8 imu_adapter_init(void)
{
    imu_irq_count = 0;
    imu_update_count = 0;
    imu_invalid_angle_count = 0;
    imu_fallback_angle_count = 0;
    imu_raw_poll_count = 0;
    imu_invalid_angle_streak = 0;
    imu_mode_debug = IMU_ADAPTER_USE_QUATERNION_MODE ? IMU_MODE_DEBUG_QUATERNION : IMU_MODE_DEBUG_RAW_POLLING;
    imu_reset_calibration();
    imu_pitch_gyro_candidate = 0.0f;
    imu_roll_gyro_candidate = 0.0f;
    imu_last_valid_pitch = 0.0f;
    imu_last_valid_roll = 0.0f;
    imu_last_valid_yaw = 0.0f;

#if IMU_ADAPTER_USE_QUATERNION_MODE
    return imu660rc_init(IMU660RC_QUARTERNION_480HZ);
#else
    return imu660rc_init(IMU660RC_QUARTERNION_DISABLE);
#endif
}

void imu_adapter_irq_hook(void)
{
    imu_irq_count++;
    imu660rc_callback();
}

void imu_adapter_update(void)
{
    float gx;
    float gy;
    float gz;
    float ax;
    float ay;
    float az;
    float pitch = imu_last_valid_pitch;
    float roll = imu_last_valid_roll;
    float yaw = imu_last_valid_yaw;
    float fallback_pitch;
    float fallback_roll;
    float pitch_gyro_raw;
    float pitch_gyro;
    float pitch_fused;
    uint8 angle_valid = 0;
    uint8 cal_completed_now = 0;

    imu_update_count++;

#if !IMU_ADAPTER_USE_QUATERNION_MODE
    imu660rc_get_acc();
    imu660rc_get_gyro();
    imu_raw_poll_count++;
#endif

    gx = imu660rc_gyro_transition(imu660rc_gyro_x);
    gy = imu660rc_gyro_transition(imu660rc_gyro_y);
    gz = imu660rc_gyro_transition(imu660rc_gyro_z);
    ax = imu660rc_acc_transition(imu660rc_acc_x);
    ay = imu660rc_acc_transition(imu660rc_acc_y);
    az = imu660rc_acc_transition(imu660rc_acc_z);
    imu_acc_norm = sqrtf((ax * ax) + (ay * ay) + (az * az));
    pitch_gyro_raw = IMU_GYRO_PITCH_SIGN * imu_select_gyro_axis(gx, gy, gz, IMU_GYRO_PITCH_AXIS);
    imu_pitch_gyro_raw = pitch_gyro_raw;
    imu_pitch_gyro_candidate = pitch_gyro_raw;
    imu_roll_gyro_candidate = IMU_GYRO_ROLL_SIGN * imu_select_gyro_axis(gx, gy, gz, IMU_GYRO_ROLL_AXIS);

#if IMU_ADAPTER_USE_QUATERNION_MODE
    pitch = imu660rc_pitch;
    roll = imu660rc_roll;
    yaw = imu660rc_yaw;
    angle_valid = (uint8)((0u < imu_irq_count) && imu_angle_is_valid(pitch, roll, yaw));
#else
    if(imu_acc_angle_fallback(ax, ay, az, &pitch, &roll))
    {
        yaw = 0.0f;
        imu_pitch_acc = pitch;
        imu_roll_acc = roll;
        angle_valid = (uint8)(imu_angle_is_valid(pitch, roll, yaw) && isfinite(pitch_gyro_raw));
    }
#endif

    if(angle_valid)
    {
        cal_completed_now = imu_apply_calibration(pitch, roll, pitch_gyro_raw, gx, gy, gz, imu_acc_norm);
        imu_invalid_angle_streak = 0;
        if(imu_cal_done && !cal_completed_now)
        {
            imu_pitch_acc_zero = pitch - imu_pitch_zero_offset;
            imu_roll_acc_zero = roll - imu_roll_zero_offset;
            pitch_gyro = pitch_gyro_raw - imu_pitch_gyro_bias;
            pitch_fused = (IMU_PITCH_FUSION_ALPHA * (imu_pitch_fused + (pitch_gyro * IMU_ADAPTER_DT_SEC))) +
                          ((1.0f - IMU_PITCH_FUSION_ALPHA) * imu_pitch_acc_zero);
            if(imu_angle_is_valid(imu_pitch_acc_zero, imu_roll_acc_zero, yaw) &&
               isfinite(pitch_gyro) &&
               isfinite(pitch_fused))
            {
                imu_pitch_gyro = pitch_gyro;
                imu_pitch_fused = pitch_fused;
                imu_last_valid_pitch = pitch_fused;
                imu_last_valid_roll = imu_roll_acc_zero;
                imu_last_valid_yaw = yaw;
                imu_adapter_data.angle.pitch_a = pitch_fused;
                imu_adapter_data.angle.roll_a = imu_roll_acc_zero;
                imu_adapter_data.angle.yaw_a = yaw;
            }
            else
            {
                imu_invalid_angle_count++;
                imu_adapter_data.angle.pitch_a = imu_last_valid_pitch;
                imu_adapter_data.angle.roll_a = imu_last_valid_roll;
                imu_adapter_data.angle.yaw_a = imu_last_valid_yaw;
            }
        }
        else if(!imu_cal_done)
        {
            imu_pitch_acc_zero = pitch;
            imu_roll_acc_zero = roll;
            imu_pitch_gyro = 0.0f;
            imu_adapter_data.angle.pitch_a = imu_last_valid_pitch;
            imu_adapter_data.angle.roll_a = imu_last_valid_roll;
            imu_adapter_data.angle.yaw_a = imu_last_valid_yaw;
        }
        else
        {
            imu_pitch_acc_zero = 0.0f;
            imu_roll_acc_zero = 0.0f;
            imu_pitch_gyro = 0.0f;
            imu_adapter_data.angle.pitch_a = imu_last_valid_pitch;
            imu_adapter_data.angle.roll_a = imu_last_valid_roll;
            imu_adapter_data.angle.yaw_a = imu_last_valid_yaw;
        }
    }
    else
    {
        imu_invalid_angle_count++;
        imu_invalid_angle_streak++;
#if IMU_ADAPTER_USE_QUATERNION_MODE
        if((imu_invalid_angle_streak >= IMU_FALLBACK_INVALID_LIMIT) &&
           imu_acc_angle_fallback(ax, ay, az, &fallback_pitch, &fallback_roll))
        {
            imu_fallback_angle_count++;
            imu_adapter_data.angle.pitch_a = fallback_pitch;
            imu_adapter_data.angle.roll_a = fallback_roll;
            imu_adapter_data.angle.yaw_a = imu_last_valid_yaw;
        }
        else
#endif
        {
            imu_adapter_data.angle.pitch_a = imu_last_valid_pitch;
            imu_adapter_data.angle.roll_a = imu_last_valid_roll;
            imu_adapter_data.angle.yaw_a = imu_last_valid_yaw;
        }
    }

    imu_adapter_data.data.gx_a = gx;
    imu_adapter_data.data.gy_a = gy;
    imu_adapter_data.data.gz_a = gz;

    imu_adapter_data.data.ax = ax;
    imu_adapter_data.data.ay = ay;
    imu_adapter_data.data.az = az;
}

const IMU_Data_t *imu_adapter_get_data(void)
{
    return &imu_adapter_data;
}

float imu_adapter_get_pitch_gyro(void)
{
    return imu_pitch_gyro;
}
