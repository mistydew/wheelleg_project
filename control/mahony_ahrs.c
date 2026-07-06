#include "mahony_ahrs.h"

#include <math.h>

#define MAHONY_DEFAULT_SAMPLE_FREQ_HZ  (500.0f)
#define MAHONY_DEG_TO_RAD              (0.017453292519943295f)
#define MAHONY_RAD_TO_DEG              (57.29577951308232f)
#define MAHONY_EPSILON                 (0.000001f)

static float mahony_inv_sqrt(float x)
{
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long *)&y;
    i = 0x5f3759df - (i >> 1);
    y = *(float *)&i;
    y = y * (1.5f - (halfx * y * y));
    y = y * (1.5f - (halfx * y * y));
    return y;
}

static uint8 mahony_vector_is_valid(float x, float y, float z)
{
    if(!isfinite(x) || !isfinite(y) || !isfinite(z))
    {
        return 0;
    }

    return (uint8)((fabsf(x) + fabsf(y) + fabsf(z)) > MAHONY_EPSILON);
}

static void mahony_ahrs_normalize_quaternion(MahonyAHRS_t *ahrs)
{
    float recip_norm;

    recip_norm = mahony_inv_sqrt((ahrs->q0 * ahrs->q0) +
                                 (ahrs->q1 * ahrs->q1) +
                                 (ahrs->q2 * ahrs->q2) +
                                 (ahrs->q3 * ahrs->q3));

    ahrs->q0 *= recip_norm;
    ahrs->q1 *= recip_norm;
    ahrs->q2 *= recip_norm;
    ahrs->q3 *= recip_norm;
    ahrs->angles_computed = 0;
}

static void mahony_ahrs_integrate_quaternion(MahonyAHRS_t *ahrs,
                                             float gx,
                                             float gy,
                                             float gz)
{
    float qa;
    float qb;
    float qc;

    gx *= 0.5f * ahrs->inv_sample_freq;
    gy *= 0.5f * ahrs->inv_sample_freq;
    gz *= 0.5f * ahrs->inv_sample_freq;

    qa = ahrs->q0;
    qb = ahrs->q1;
    qc = ahrs->q2;

    ahrs->q0 += (-qb * gx) - (qc * gy) - (ahrs->q3 * gz);
    ahrs->q1 += (qa * gx) + (qc * gz) - (ahrs->q3 * gy);
    ahrs->q2 += (qa * gy) - (qb * gz) + (ahrs->q3 * gx);
    ahrs->q3 += (qa * gz) + (qb * gy) - (qc * gx);

    mahony_ahrs_normalize_quaternion(ahrs);
}

static void mahony_ahrs_apply_feedback(MahonyAHRS_t *ahrs,
                                       float *gx,
                                       float *gy,
                                       float *gz,
                                       float halfex,
                                       float halfey,
                                       float halfez)
{
    if(ahrs->two_ki > 0.0f)
    {
        ahrs->integral_fbx += ahrs->two_ki * halfex * ahrs->inv_sample_freq;
        ahrs->integral_fby += ahrs->two_ki * halfey * ahrs->inv_sample_freq;
        ahrs->integral_fbz += ahrs->two_ki * halfez * ahrs->inv_sample_freq;
        *gx += ahrs->integral_fbx;
        *gy += ahrs->integral_fby;
        *gz += ahrs->integral_fbz;
    }
    else
    {
        ahrs->integral_fbx = 0.0f;
        ahrs->integral_fby = 0.0f;
        ahrs->integral_fbz = 0.0f;
    }

    *gx += ahrs->two_kp * halfex;
    *gy += ahrs->two_kp * halfey;
    *gz += ahrs->two_kp * halfez;
}

static void mahony_ahrs_compute_angles(MahonyAHRS_t *ahrs)
{
    if((0 == ahrs) || ahrs->angles_computed)
    {
        return;
    }

    ahrs->roll = atan2f((ahrs->q0 * ahrs->q1) + (ahrs->q2 * ahrs->q3),
                        0.5f - (ahrs->q1 * ahrs->q1) - (ahrs->q2 * ahrs->q2));
    ahrs->pitch = asinf(-2.0f * ((ahrs->q1 * ahrs->q3) - (ahrs->q0 * ahrs->q2)));
    ahrs->yaw = atan2f((ahrs->q1 * ahrs->q2) + (ahrs->q0 * ahrs->q3),
                       0.5f - (ahrs->q2 * ahrs->q2) - (ahrs->q3 * ahrs->q3));
    ahrs->angles_computed = 1;
}

void mahony_ahrs_reset(MahonyAHRS_t *ahrs)
{
    if(0 == ahrs)
    {
        return;
    }

    ahrs->q0 = 1.0f;
    ahrs->q1 = 0.0f;
    ahrs->q2 = 0.0f;
    ahrs->q3 = 0.0f;
    ahrs->integral_fbx = 0.0f;
    ahrs->integral_fby = 0.0f;
    ahrs->integral_fbz = 0.0f;
    ahrs->roll = 0.0f;
    ahrs->pitch = 0.0f;
    ahrs->yaw = 0.0f;
    ahrs->angles_computed = 0;
}

void mahony_ahrs_init(MahonyAHRS_t *ahrs, float sample_freq_hz)
{
    if(0 == ahrs)
    {
        return;
    }

    if((sample_freq_hz <= 0.0f) || !isfinite(sample_freq_hz))
    {
        sample_freq_hz = MAHONY_DEFAULT_SAMPLE_FREQ_HZ;
    }

    ahrs->two_kp = MAHONY_TWO_KP;
    ahrs->two_ki = MAHONY_TWO_KI;
    ahrs->inv_sample_freq = 1.0f / sample_freq_hz;
    mahony_ahrs_reset(ahrs);
}

void mahony_ahrs_set_gains(MahonyAHRS_t *ahrs, float two_kp, float two_ki)
{
    if(0 == ahrs)
    {
        return;
    }

    if(isfinite(two_kp) && (two_kp >= 0.0f))
    {
        ahrs->two_kp = two_kp;
    }

    if(isfinite(two_ki) && (two_ki >= 0.0f))
    {
        ahrs->two_ki = two_ki;
    }
}

void mahony_ahrs_align(MahonyAHRS_t *ahrs,
                       float ax,
                       float ay,
                       float az,
                       float mx,
                       float my,
                       float mz)
{
    float recip_norm;
    float init_roll;
    float init_pitch;
    float init_yaw;
    float sin_roll;
    float cos_roll;
    float sin_pitch;
    float cos_pitch;
    float mag_x;
    float mag_y;
    float cr;
    float sr;
    float cp;
    float sp;
    float cy;
    float sy;

    if((0 == ahrs) ||
       !mahony_vector_is_valid(ax, ay, az) ||
       !mahony_vector_is_valid(mx, my, mz))
    {
        return;
    }

    recip_norm = mahony_inv_sqrt((ax * ax) + (ay * ay) + (az * az));
    ax *= recip_norm;
    ay *= recip_norm;
    az *= recip_norm;

    recip_norm = mahony_inv_sqrt((mx * mx) + (my * my) + (mz * mz));
    mx *= recip_norm;
    my *= recip_norm;
    mz *= recip_norm;

    init_pitch = atan2f(-ax, az);
    init_roll = atan2f(ay, az);
    sin_roll = sinf(init_roll);
    cos_roll = cosf(init_roll);
    sin_pitch = sinf(init_pitch);
    cos_pitch = cosf(init_pitch);

    mag_x = (mx * cos_pitch) + (my * sin_roll * sin_pitch) +
            (mz * cos_roll * sin_pitch);
    mag_y = (my * cos_roll) - (mz * sin_roll);
    init_yaw = atan2f(-mag_y, mag_x);

    cr = cosf(init_roll * 0.5f);
    sr = sinf(init_roll * 0.5f);
    cp = cosf(init_pitch * 0.5f);
    sp = sinf(init_pitch * 0.5f);
    cy = cosf(init_yaw * 0.5f);
    sy = sinf(init_yaw * 0.5f);

    ahrs->q0 = (cr * cp * cy) + (sr * sp * sy);
    ahrs->q1 = (sr * cp * cy) - (cr * sp * sy);
    ahrs->q2 = (cr * sp * cy) + (sr * cp * sy);
    ahrs->q3 = (cr * cp * sy) - (sr * sp * cy);
    ahrs->integral_fbx = 0.0f;
    ahrs->integral_fby = 0.0f;
    ahrs->integral_fbz = 0.0f;
    mahony_ahrs_normalize_quaternion(ahrs);
}

void mahony_ahrs_update_imu(MahonyAHRS_t *ahrs,
                            float gx,
                            float gy,
                            float gz,
                            float ax,
                            float ay,
                            float az)
{
    float recip_norm;
    float halfvx;
    float halfvy;
    float halfvz;
    float halfex;
    float halfey;
    float halfez;
    float q0q0;
    float q3q3;

    if((0 == ahrs) ||
       !isfinite(gx) || !isfinite(gy) || !isfinite(gz) ||
       !isfinite(ax) || !isfinite(ay) || !isfinite(az))
    {
        return;
    }

    gx *= MAHONY_DEG_TO_RAD;
    gy *= MAHONY_DEG_TO_RAD;
    gz *= MAHONY_DEG_TO_RAD;

    if(mahony_vector_is_valid(ax, ay, az))
    {
        recip_norm = mahony_inv_sqrt((ax * ax) + (ay * ay) + (az * az));
        ax *= recip_norm;
        ay *= recip_norm;
        az *= recip_norm;

        q0q0 = ahrs->q0 * ahrs->q0;
        q3q3 = ahrs->q3 * ahrs->q3;

        halfvx = (ahrs->q1 * ahrs->q3) - (ahrs->q0 * ahrs->q2);
        halfvy = (ahrs->q0 * ahrs->q1) + (ahrs->q2 * ahrs->q3);
        halfvz = q0q0 - 0.5f + q3q3;

        halfex = (ay * halfvz) - (az * halfvy);
        halfey = (az * halfvx) - (ax * halfvz);
        halfez = (ax * halfvy) - (ay * halfvx);

        mahony_ahrs_apply_feedback(ahrs, &gx, &gy, &gz, halfex, halfey, halfez);
    }

    mahony_ahrs_integrate_quaternion(ahrs, gx, gy, gz);
}

void mahony_ahrs_update(MahonyAHRS_t *ahrs,
                        float gx,
                        float gy,
                        float gz,
                        float ax,
                        float ay,
                        float az,
                        float mx,
                        float my,
                        float mz)
{
    float recip_norm;
    float q0q0;
    float q0q1;
    float q0q2;
    float q0q3;
    float q1q1;
    float q1q2;
    float q1q3;
    float q2q2;
    float q2q3;
    float q3q3;
    float hx;
    float hy;
    float bx;
    float bz;
    float halfvx;
    float halfvy;
    float halfvz;
    float halfwx;
    float halfwy;
    float halfwz;
    float halfex;
    float halfey;
    float halfez;

    if((0 == ahrs) ||
       !isfinite(gx) || !isfinite(gy) || !isfinite(gz) ||
       !isfinite(ax) || !isfinite(ay) || !isfinite(az))
    {
        return;
    }

    if(!mahony_vector_is_valid(mx, my, mz))
    {
        mahony_ahrs_update_imu(ahrs, gx, gy, gz, ax, ay, az);
        return;
    }

    gx *= MAHONY_DEG_TO_RAD;
    gy *= MAHONY_DEG_TO_RAD;
    gz *= MAHONY_DEG_TO_RAD;

    if(mahony_vector_is_valid(ax, ay, az))
    {
        recip_norm = mahony_inv_sqrt((ax * ax) + (ay * ay) + (az * az));
        ax *= recip_norm;
        ay *= recip_norm;
        az *= recip_norm;

        recip_norm = mahony_inv_sqrt((mx * mx) + (my * my) + (mz * mz));
        mx *= recip_norm;
        my *= recip_norm;
        mz *= recip_norm;

        q0q0 = ahrs->q0 * ahrs->q0;
        q0q1 = ahrs->q0 * ahrs->q1;
        q0q2 = ahrs->q0 * ahrs->q2;
        q0q3 = ahrs->q0 * ahrs->q3;
        q1q1 = ahrs->q1 * ahrs->q1;
        q1q2 = ahrs->q1 * ahrs->q2;
        q1q3 = ahrs->q1 * ahrs->q3;
        q2q2 = ahrs->q2 * ahrs->q2;
        q2q3 = ahrs->q2 * ahrs->q3;
        q3q3 = ahrs->q3 * ahrs->q3;

        hx = 2.0f * ((mx * (0.5f - q2q2 - q3q3)) +
                     (my * (q1q2 - q0q3)) +
                     (mz * (q1q3 + q0q2)));
        hy = 2.0f * ((mx * (q1q2 + q0q3)) +
                     (my * (0.5f - q1q1 - q3q3)) +
                     (mz * (q2q3 - q0q1)));
        bx = sqrtf((hx * hx) + (hy * hy));
        bz = 2.0f * ((mx * (q1q3 - q0q2)) +
                     (my * (q2q3 + q0q1)) +
                     (mz * (0.5f - q1q1 - q2q2)));

        halfvx = q1q3 - q0q2;
        halfvy = q0q1 + q2q3;
        halfvz = q0q0 - 0.5f + q3q3;
        halfwx = (bx * (0.5f - q2q2 - q3q3)) + (bz * (q1q3 - q0q2));
        halfwy = (bx * (q1q2 - q0q3)) + (bz * (q0q1 + q2q3));
        halfwz = (bx * (q0q2 + q1q3)) + (bz * (0.5f - q1q1 - q2q2));

        halfex = ((ay * halfvz) - (az * halfvy)) +
                 ((my * halfwz) - (mz * halfwy));
        halfey = ((az * halfvx) - (ax * halfvz)) +
                 ((mz * halfwx) - (mx * halfwz));
        halfez = ((ax * halfvy) - (ay * halfvx)) +
                 ((mx * halfwy) - (my * halfwx));

        mahony_ahrs_apply_feedback(ahrs, &gx, &gy, &gz, halfex, halfey, halfez);
    }

    mahony_ahrs_integrate_quaternion(ahrs, gx, gy, gz);
}

float mahony_ahrs_get_roll_rad(MahonyAHRS_t *ahrs)
{
    if(0 == ahrs)
    {
        return 0.0f;
    }

    mahony_ahrs_compute_angles(ahrs);
    return ahrs->roll;
}

float mahony_ahrs_get_pitch_rad(MahonyAHRS_t *ahrs)
{
    if(0 == ahrs)
    {
        return 0.0f;
    }

    mahony_ahrs_compute_angles(ahrs);
    return ahrs->pitch;
}

float mahony_ahrs_get_yaw_rad(MahonyAHRS_t *ahrs)
{
    if(0 == ahrs)
    {
        return 0.0f;
    }

    mahony_ahrs_compute_angles(ahrs);
    return ahrs->yaw;
}

float mahony_ahrs_get_roll(MahonyAHRS_t *ahrs)
{
    return mahony_ahrs_get_roll_rad(ahrs) * MAHONY_RAD_TO_DEG;
}

float mahony_ahrs_get_pitch(MahonyAHRS_t *ahrs)
{
    return mahony_ahrs_get_pitch_rad(ahrs) * MAHONY_RAD_TO_DEG;
}

float mahony_ahrs_get_yaw(MahonyAHRS_t *ahrs)
{
    return (mahony_ahrs_get_yaw_rad(ahrs) * MAHONY_RAD_TO_DEG) + 180.0f;
}
