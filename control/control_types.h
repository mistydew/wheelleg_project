#ifndef CONTROL_TYPES_H
#define CONTROL_TYPES_H

#include "zf_common_typedef.h"

typedef struct
{
    float gx_a;     // deg/s
    float gy_a;     // deg/s
    float gz_a;     // deg/s
    float ax;       // IMU driver converted acceleration unit
    float ay;       // IMU driver converted acceleration unit
    float az;       // IMU driver converted acceleration unit
} IMU_RawData_t;

typedef struct
{
    float pitch_a;  // deg
    float roll_a;   // deg
    float yaw_a;    // deg
} IMU_Angle_t;

typedef struct
{
    IMU_RawData_t data;
    IMU_Angle_t angle;
} IMU_Data_t;

typedef struct
{
    int16 left;
    int16 right;
} Motor_Output_t;

typedef struct
{
    IMU_Data_t imu;
    Motor_Output_t motor;
    uint8 enabled;
} Control_State_t;

#endif
