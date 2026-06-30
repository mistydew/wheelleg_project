/*
 * PID.h
 *
 * Created on: 2023年11月30日
 *      Author: Administrator
 */

#ifndef CODE_PID_H_
#define CODE_PID_H_
#include "zf_common_typedef.h"
#include"filter.h"
#include "lcd_menu.h"

typedef struct
{
  float Last_Time;
  float Now_Time;
  float Time_Delta;
  uint16 Time_Delta_INT;// 单位 ms
}Testime;

typedef enum
{
     Pitch_Angle_Controler,
     Pitch_Gyro_Controler,
     Speed_Controler,
     Roll_Compensate_Controler,
     Cal_Curvature_Controler,
     Turn_Gyro_Controler,
     Bridge_yaw_Controler
}Controler_Label;

typedef struct
{
    uint8 Err_Limit_Flag :1;// PID控制说明
    uint8 Integrate_Limit_Flag :1;// PID控制说明
    uint8 Integrate_Separation_Flag :1;// PID控制说明
    float Expect;// expect
    float FeedBack;// feedback
    float Err;// 偏
    float Last_Err;// 上次误差
    float Err_Max;// 误差最大值
    float Integrate_Separation_Err;// integrateseparationERR
    float Integrate;// integrate
    float Integrate_Max;// integrate最大值
    int Kp;// KP
    int Ki;// KI
    int Kd;// KD
    float Control_OutPut;// 控制输出
    float Last_Control_OutPut;// 上次控制输出
    float Pre_Last_Control_OutPut;// 上上次控制输出
    int Control_OutPut_Limit;// 控制输出限幅
    /***************************************/
    float Pre_Last_Err;// PRElastERR
    float Adaptable_Kd;// adaptableKD
    float Last_FeedBack;// lastfeedback
    float Dis_Err;// DISERR
    float Dis_Error_History[5];// DISerrorhistory
    float Err_LPF;
    float Last_Err_LPF;
    float Dis_Err_LPF;
    float Last_Dis_Err_LPF;
    float Pre_Last_Dis_Err_LPF;
    Butter_BufferData Control_Device_LPF_Buffer;// 低通滤波缓存
    Testime PID_Controller_Dt;
    float Scale_Kp;
    float Scale_Ki;
    float Scale_Kd;
    Controler_Label label;
    // 自学习 PID 参数
    float s1;
    float s2;
    float s3;
    float n;// N
    float lastExpect;
    uint8 auto_flag;// 自学习标志
}PID_Controler;



typedef struct
{
     PID_Controler Pitch_Angle_Control;
     PID_Controler Pitch_Gyro_Control;
     PID_Controler Speed_Control;
     PID_Controler Roll_Compensate_Control;
     PID_Controler Cal_Curvature_Control;
     PID_Controler Turn_Gyro_Control;
     PID_Controler  Bridge_yaw_Control;
}AllControler;

float findYCoordinate(float x1, float y1, float x2, float y2, float a);
extern  AllControler Total_Controler;
extern int ANLE_P;
void Total_PID_Init(void);
float PID_Control(PID_Controler *Controler);
float PID_Control_Div_LPF(PID_Controler *Controler);
float PID_Control_Err_LPF(PID_Controler *Controler);
void Take_Off_Reset(void);
float Differential_Forward_PID_Control_Div_LPF(PID_Controler *Controler);
float PID_Control_Div_LPF_For_Gyro(PID_Controler *Controler);
void Test_Period(Testime *Time_Lab);
float constrain_float(float amt, float low, float high);
int16_t constrain_int16_t(int16_t amt, int16_t low, int16_t high);
int16_t Sign1(float Input);
float PID_Control_NL_AUTO(PID_Controler *Controler);
float tansing(float e,float p,float r);
float PID_Servo_Control(PID_Controler *Controler);
float NL_KP(float e);
extern float output;
float PID_Control_Div_LPF2(PID_Controler *Controler);
float PID_Control_Div_LPF_For_Gyro2(PID_Controler *Controler);
#endif /* CODE_PID_H_ */
