/* 姿态解算说明 */
#include "Attitude.h"
#include "QuaternionEKF.h"
#include "icm42688.h"
//==================================================================================================
#define gyroscope_threshold 10
//==================================================================================================
// 0椋樺垵濮嬪寲杩欎簺
#pragma section all "cpu0_dsram"         // 将变量放pu0_dsram 提高速度
//--------------------------------------------------------------------------------------
    static float gyroscopeOffset[3] = {0.0f, 0.0f, 0.0f};    //gyro
    float gyroscope[3] ={0.0f,0.0f,0.0f};                   //gyro
    float accelerometer[3] = {0.0f, 0.0f, 0.0f};    //acc
    float magnetometer[3] = {0.0f, 0.0f, 0.0f};     //mag
    float eulerAngle[3] = {0.0f, 0.0f, 0.0f};       //euler angle
    Butter_Parameter Gyro_Parameter;
    Butter_Parameter Accel_Parameter;
//--------------------------------------------------------------------------------------

    imu_Data_All_s IMU;
//===================================================================================================

//   void Attitude_Init()
//  {
//  //  IMU_QuaternionEKF_Init(10, 0.001, 10000000, 1, 0.002f,0);
//
// 姿态解算说明
//    //===========================================================================================
//
//    for (int i = 0; i < 1000; ++i) { //0婕傚垵濮嬪寲
//        icm20602_get_acc();
//        icm20602_get_gyro();
//
// 0漂初始化阈判断
////        if(fabsf(icm20602_gyro_transition(icm20602_gyro_x))+ fabsf(icm20602_gyro_transition(icm20602_gyro_y))+
////           fabsf(icm20602_gyro_transition(icm20602_gyro_z))<gyroscope_threshold)
//        {
//            gyroscopeOffset[0] += icm20602_gyro_transition(icm20602_gyro_x);
//            gyroscopeOffset[1] += icm20602_gyro_transition(icm20602_gyro_y);
//            gyroscopeOffset[2] += icm20602_gyro_transition(icm20602_gyro_z);
//        }
////        else
////        {
// i--; //超过阈了再取
////        }
//        system_delay_ms(2);
//    }
//    gyroscopeOffset[0]/=1000;
//    gyroscopeOffset[1]/=1000;
//    gyroscopeOffset[2]/=1000;
//
//    //=============================================================================================
//
// Mahony_Init(500); //设置采样
//    icm20602_get_acc();
// MahonyAHRSinit(icm20602_acc_transition(icm20602_acc_x),icm20602_acc_transition(icm20602_acc_y),icm20602_acc_transition(icm20602_acc_z),0,0,0); //上电忟开始初始化
//
//  }
//
//void Attitude_Calculate()
//{
//    // replace this with actual gyroscope data in degrees/s
//    icm20602_get_acc();
//    icm20602_get_gyro();
//    //imu963ra_get_mag();
//
//    gyroscope[0]= icm20602_gyro_transition(icm20602_gyro_x);
//    gyroscope[1]= icm20602_gyro_transition(icm20602_gyro_y);
//    gyroscope[2]= icm20602_gyro_transition(icm20602_gyro_z);
//    accelerometer[0]=icm20602_acc_transition(icm20602_acc_x);
//    accelerometer[1]=icm20602_acc_transition(icm20602_acc_y);
//    accelerometer[2]=icm20602_acc_transition(icm20602_acc_z); // replace this with actual accelerometer data in g
//
////    accelerometer[0]=LPButterworth(imu660ra_acc_transition(imu660ra_acc_x) ,&accel_filter_buf[0],&Accel_Parameter);
////    accelerometer[1]=LPButterworth(imu660ra_acc_transition(imu660ra_acc_y) ,&accel_filter_buf[1],&Accel_Parameter);
////    accelerometer[2]=LPButterworth(imu660ra_acc_transition(imu660ra_acc_z) ,&accel_filter_buf[2],&Accel_Parameter);
//    //magnetometer[0]=imu660ra_mag_transition(imu660ra_mag_x);
//    //magnetometer[1]=imu660ra_mag_transition(imu963ra_mag_y);
//    //magnetometer[2]=imu660ra_mag_transition(imu963ra_mag_z);// replace this with actual magnetometer data in arbitrary units;
////    gyroscope[0]= imu660ra_gyro_transition(imu660ra_gyro_x);
////    gyroscope[1]= imu660ra_gyro_transition(imu660ra_gyro_y);
////    gyroscope[2]= imu660ra_gyro_transition(imu660ra_gyro_z);
//
//    gyroscope[0]-= gyroscopeOffset[0];
//    gyroscope[1]-= gyroscopeOffset[1];
//    gyroscope[2]-= gyroscopeOffset[2];
////    gyroscope[0]=LPButterworth(gyroscope[0],&gyro_filter_buf[0],&Gyro_Parameter);
////    gyroscope[1]=LPButterworth(gyroscope[1],&gyro_filter_buf[1],&Gyro_Parameter);
////    gyroscope[2]=LPButterworth(gyroscope[2],&gyro_filter_buf[2],&Gyro_Parameter);
////===================================================================================================
//    Mahony_update(gyroscope[0],gyroscope[1],gyroscope[2],accelerometer[0],accelerometer[1],accelerometer[2],0,0,0);
//    Mahony_computeAngles();
//    eulerAngle[0]=getPitch();
//    eulerAngle[1]=getRoll();
//    eulerAngle[2]=getYaw();
// //   IMU_QuaternionEKF_Update(gyroscope[0],gyroscope[1],gyroscope[2],accelerometer[0],accelerometer[1],accelerometer[2]);
//
//}
//    void Attitude_Init()
//    {
//        FUNC(init)();
//        system_delay_ms(100);
// 姿态解算说明
//        //===========================================================================================
//        for (int i = 0; i < 1000; ++i) { //0婕傚垵濮嬪寲
//    //        imu660ra_get_gyro();
//    //        imu660ra_get_gyro();
//            FUNC(get_gyro)();
// 0漂初始化阈判断
//            if(fabsf(gyroscope[0])+ fabsf(gyroscope[1])+ fabsf(gyroscope[2])<gyroscope_threshold) {
//                gyroscopeOffset[0] += FUNC(gyro_transition)(FUNC(gyro_x))* 0.0174533f;
//                gyroscopeOffset[1] += FUNC(gyro_transition)(FUNC(gyro_y))* 0.0174533f;
//                gyroscopeOffset[2] += FUNC(gyro_transition)(FUNC(gyro_z))* 0.0174533f;
//            }
//            else
//            {
// i--; //超过阈了再取
//            }
// system_delay_ms(2); //按照臷的采样率来取 demo1000Hz1ms世
//        }
//        gyroscopeOffset[0]/=1000;
//        gyroscopeOffset[1]/=1000;
//        gyroscopeOffset[2]/=1000;
//
//        //=============================================================================================
//
//    }
//
//    #define cheat_define 0.0016
//    void Attitude_Calculate()
//    {
//        // replace this with actual gyroscope data in degrees/s
//        FUNC(get_acc)();
//        FUNC(get_gyro)();
//        //imu963ra_get_mag();
// 要进行度切 具体角度单位请看下面的注
//        gyroscope[0]= FUNC(gyro_transition)(FUNC(gyro_x))* 0.0174533f;
//        gyroscope[1]= FUNC(gyro_transition)(FUNC(gyro_y))* 0.0174533f;
//        gyroscope[2]= FUNC(gyro_transition)(FUNC(gyro_z))* 0.0174533f;
//        accelerometer[0]=FUNC(gyro_transition)(FUNC(acc_x));
//        accelerometer[1]=FUNC(gyro_transition)(FUNC(acc_y));
//        accelerometer[2]=FUNC(gyro_transition)(FUNC(acc_z));
//        //=================================================================
// 减去零 如果前面零漂去了 这里记得注释
//        gyroscope[0]-= gyroscopeOffset[0];
//        gyroscope[1]-= gyroscopeOffset[1];
//        gyroscope[2]-= gyroscopeOffset[2];
//
// 作弊 cheat_define 昘 小于多少值就罛，你也可以把下面三句话注释了
//        //===============================================================================
////        if(fabsf(gyroscope[0])<cheat_define) gyroscope[0]=0;
////        if(fabsf(gyroscope[1])<cheat_define) gyroscope[1]=0;
////        if(fabsf(gyroscope[2])<cheat_define) gyroscope[2]=0;
//        //===================================================================================
// gpio_set_level(P20_0,1); 我拿来测运算时间
//    //===================================================================================================
//        IMU_QuaternionEKF_Update(gyroscope[0],gyroscope[1],gyroscope[2],accelerometer[0],accelerometer[1],accelerometer[2]);
//       // gpio_set_level(P20_0,0);
// 姿解 后三位为磁力计，舸用就 0
//    }



    void Attitude_Init()
    {
        Init_ICM42688();
        system_delay_ms(100);
        IMU_QuaternionEKF_Init(20, 0.004, 300000, 0.998, 0.002f,0); // F
        //===========================================================================================
        for (int i = 0; i < 1000; ++i) { //0婕傚垵濮嬪寲
            Get_Gyro_ICM42688();
            // 0漂初始化阈判断
            if(fabsf(gyroscope[0])+ fabsf(gyroscope[1])+ fabsf(gyroscope[2])<gyroscope_threshold) {
                gyroscopeOffset[0] += icm42688_gyro_x* 0.0174533f;
                gyroscopeOffset[1] += icm42688_gyro_y* 0.0174533f;
                gyroscopeOffset[2] += icm42688_gyro_z* 0.0174533f;
            }
            else
            {
                i--;   // 超过阈了再取
            }
            system_delay_ms(2);  // 按照臷的采样率来取 demo1000Hz1ms世
        }
        gyroscopeOffset[0]/=1000;
        gyroscopeOffset[1]/=1000;
        gyroscopeOffset[2]/=1000;

        //=============================================================================================

    }

    #define cheat_define 0.0016
    void Attitude_Calculate()
    {
        // replace this with actual gyroscope data in degrees/s
        Get_Acc_ICM42688();
        Get_Gyro_ICM42688();
        //imu963ra_get_mag();
        // 要进行度切 具体角度单位请看下面的注
        gyroscope[0]= icm42688_gyro_x* 0.0174533f;
        gyroscope[1]= icm42688_gyro_y* 0.0174533f;
        gyroscope[2]= icm42688_gyro_z* 0.0174533f;
        accelerometer[0]=icm42688_acc_x;
        accelerometer[1]=icm42688_acc_y;
        accelerometer[2]=icm42688_acc_z;
        //=================================================================
        // 减去零 如果前面零漂去了 这里记得注释
        gyroscope[0]-= gyroscopeOffset[0];
        gyroscope[1]-= gyroscopeOffset[1];
        gyroscope[2]-= gyroscopeOffset[2];

        // 作弊 cheat_define 昘 小于多少值就罛，你也可以把下面三句话注释了
        //===============================================================================
//        if(fabsf(gyroscope[0])<cheat_define) gyroscope[0]=0;
//        if(fabsf(gyroscope[1])<cheat_define) gyroscope[1]=0;
//        if(fabsf(gyroscope[2])<cheat_define) gyroscope[2]=0;
        //===================================================================================
        // gpio_set_level(P20_0,1); 我拿来测运算时间
    //===================================================================================================
        IMU_QuaternionEKF_Update(gyroscope[0],gyroscope[1],gyroscope[2],accelerometer[0],accelerometer[1],accelerometer[2]);
       // gpio_set_level(P20_0,0);
        // 姿解 后三位为磁力计，舸用就 0
    }




//void Get_MyState()
//{
//
//    IMU.angle.pitch_a=eulerAngle[0];
//    IMU.angle.roll_a=eulerAngle[1];
//    IMU.angle.yaw_a=eulerAngle[2];
//    IMU.data.ax=accelerometer[0];
//    IMU.data.ay=accelerometer[1];
//    IMU.data.az=accelerometer[2];
//
//    //IMU.data.gx_a=LPButterworth(gyroscope[0],&gyro_filter_buf[0],&Gyro_Parameter);
//    IMU.data.gx_a=gyroscope[0];
//
//    IMU.data.gy_a=gyroscope[1];
//
//    //IMU.data.gz_a=LPButterworth(gyroscope[2],&gyro_filter_buf[2],&Gyro_Parameter);
//    IMU.data.gz_a=-gyroscope[2];
////    angle.Pitch=eulerAngle[0];
////    angle.Roll=eulerAngle[1];
////    angle.Yaw=eulerAngle[2];
//}

void Get_MyState()
{

    IMU.angle.pitch_a=QEKF_INS.Pitch+4;
    IMU.angle.roll_a=QEKF_INS.Roll;
    IMU.angle.yaw_a=QEKF_INS.Yaw;
    IMU.data.ax=accelerometer[0];
    IMU.data.ay=accelerometer[1];
    IMU.data.az=accelerometer[2];

    //IMU.data.gx_a=LPButterworth(gyroscope[0],&gyro_filter_buf[0],&Gyro_Parameter);
    IMU.data.gx_a=gyroscope[0]/0.0174533f;

    IMU.data.gy_a=gyroscope[1]/0.0174533f;

    //IMU.data.gz_a=LPButterworth(gyroscope[2],&gyro_filter_buf[2],&Gyro_Parameter);
    IMU.data.gz_a=-gyroscope[2]/0.0174533f;
//    angle.Pitch=eulerAngle[0];
//    angle.Roll=eulerAngle[1];
//    angle.Yaw=eulerAngle[2];
}
#pragma section all restore
