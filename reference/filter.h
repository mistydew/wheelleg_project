/*
 * filter.h
 *
 *  Created on: 2023年11月30日
 *      Author: Administrator
 */

#ifndef CODE_FILTER_H_
#define CODE_FILTER_H_
#include "zf_common_typedef.h"
/***********************************巴特沃斯滤波**********************************/
 #define M_PI_F 3.141592653589793f
typedef struct
{
 float Input_Butter[3];
 float Output_Butter[3];
}Butter_BufferData;

typedef struct
{
  float a[3];
  float b[3];
}Butter_Parameter;
//平均滑动滤波
typedef struct
{
    uint8 index;            //下标
    uint8 buffer_size;      //buffer大小
    int32 data_buffer[32];  //缓冲区
    int32 data_sum;         //数据和
    int32 data_average;     //数据平均值
}move_filter_struct;



struct KFPTypeS
{
   float P; //估算协方差
   float G; //卡尔曼增益
   float Q; //过程噪声协方差,Q增大，动态响应变快，收敛稳定性变坏
   float R; //测量噪声协方差,R增大，动态响应变慢，收敛稳定性变好
   float Output; //卡尔曼滤波器输出
}; //Kalman Filter parameter type Struct
typedef struct KFPTypeS KFPTypeS_Struct;


typedef KFPTypeS_Struct *KFPType_Struct;

////2.定义卡尔曼结构体参数并初始化
//KFPTypeS kfpVar =
//{
//    0.020, //估算协方差. 初始化值为 0.02
//    0, //卡尔曼增益. 初始化值为 0
//    0.001, //过程噪声协方差,Q增大，动态响应变快，收敛稳定性变坏. 初始化值为 0.001
//    1.000, //测量噪声协方差,R增大，动态响应变慢，收敛稳定性变好. 初始化值为 1
//    0 //卡尔曼滤波器输出. 初始化值为 0
//};

float KalmanFilter( float input);
float LPButterworth(float curr_input,Butter_BufferData *Buffer,Butter_Parameter *Parameter);
void Yijielvbo(float angle,float angle_m, float gyro_m);
void move_filter_calc(move_filter_struct *move_filter, int32 new_data);
void move_filter_init(move_filter_struct *move_filter);
void Set_Cutoff_Frequency(float sample_frequent, float cutoff_frequent,Butter_Parameter *LPF);

extern Butter_BufferData gyro_filter_buf[3],accel_filter_buf[3];


#endif /* CODE_FILTER_H_ */
