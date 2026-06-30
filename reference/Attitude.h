#ifndef TC264_ATTITUDE_H
#define TC264_ATTITUDE_H
#include "zf_common_headfile.h"
#include "icm42688.h"
// 多螺仪选择 方便替换
//======================================================================================
// 姿态解算说明
#define FUNC(name)imu660ra##_##name
//======================================================================================
void Attitude_Init(); //attitude init
void Attitude_Calculate();  //attitude calculate
void Get_MyState();
float *get_gyroscope(); //get gyroscope
float *get_accelerometer(); //get accelerometer
float *get_euler_angle(); //get euler angle
extern float eulerAngle[3];
extern float gyroscope[3];                   //gyro
extern float accelerometer[3];    //acc
typedef struct {
    float acce_x;
    float acce_y;
    float acce_z;
    float gyro_x;
    float gyro_y;
    float gyro_z;
}IMU_Offset_s;

typedef struct {
    float gx_a,gy_a,gz_a;  // 螺仪测量值（单位：angle/s
    float gx_r,gy_r,gz_r;  // 螺仪测量值（单位：rad/s
    float gx_r_old,gy_r_old,gz_r_old;
    float ax, ay, az;      // 加速度计测量（单位：m/s^2
    float ax_old, ay_old, az_old;
    IMU_Offset_s offset;    // 偏置
} imu_data_s;

// 姿态解算说明
// 姿态解算说明
// 姿态解算说明
typedef struct {
    float roll_a;      // 角度
    float pitch_a;     // 角度
    float yaw_a;       // 角度
    float yaw_s;     // 角度
    float roll_r;      // 弧度
    float pitch_r;     // 弧度
    float yaw_r;       // 弧度

}EulerAngle_s;


typedef struct {
    imu_data_s data;
    EulerAngle_s angle;
}imu_Data_All_s;
extern imu_Data_All_s IMU;
#endif
