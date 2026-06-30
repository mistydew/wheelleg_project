/*
 * PID.c
 *
 * Created on: 2023年11月30日
 *      Author: Administrator
 */
#include"PID.h"
#define E 2.71828f
#include "Attitude.h"
#define ABS(X)  (((X)>0)?(X):-(X))

Butter_Parameter Control_Device_Div_LPF_Parameter_For_Gyro;
Butter_Parameter Control_Device_Div_LPF_Parameter_For_Angle;
Butter_Parameter Control_Device_Div_LPF_Parameter_For_y_Gyro;
Butter_Parameter Control_Device_Err_LPF_Parameter;
Butter_Parameter Control_Device_Div_LPF_Parameter;
float Last_Dis[3];
int ANLE_P=500;



/*************************************************
Function: PID_Init()
Description: 初始化PID
Input: null
Output: null
Return: null
Others: null
*************************************************/ 
//默认参数库
const float Control_Unit[7][20]=
{
/*                                         Kp        Ki        Kd            */
 /*1  2  3  4  5  6   7  8   9   10  11    12        13        14  15  16  17     18*/
 {0  ,1 ,0 ,0 ,0 ,0 , 0 ,35  ,0  ,0 , 20,  140     ,0       ,140,    0  ,0 ,1000,  0.1,  0.1,  -0.01},// 俯仰角控制参数
 {0  ,1 ,0 ,0 ,0 ,0 , 0 ,500 ,0  ,0 ,8000, 800    ,50  ,    1200,    0  ,0 ,8000, 0.01,  0.01,   0.01},// 初始化PID
 {0  ,1 ,0 ,0 ,0 ,0 , 0 ,400 ,0  ,0 ,30,   800    ,60       ,80    ,0  ,0 ,200,  -0.0001,  -0.00001,  -0.0001},// PID控制说明
 {0  ,1 ,0 ,0 ,0 ,0 , 0 ,400 ,0  ,0 ,20,   180,     0       ,0   ,0  ,0 ,100,  0.01,  0.0001, -0.001},// 横滚补偿控制参数
  /* 初始化PID */
 {0  ,1 ,0 ,0 ,0 ,0 , 0 ,600 ,0 ,0 ,300,   10      ,0       ,0    ,0   ,0 ,50,  0.001,  0.1,  0.01},// 初始化PID
 {0  ,1 ,0 ,0 ,0 ,0 , 0 ,600 ,0 ,0 ,14,   160,     0     ,120    ,0   ,0 ,7000,  0.1,  1,  0.1},// PID控制说明
 {0  ,1 ,0 ,0 ,0 ,0 , 0 ,600 ,0 ,0 ,14,   300,     0     ,10    ,0   ,0 ,6000,  0.1,  0.1,  -0.1},// PID控制说明
};

AllControler Total_Controler;// totalcontroler,所有pid环会放在这个对象里
void PID_Init(PID_Controler *Controler,Controler_Label Label)
{
  Controler->Err_Limit_Flag=(uint8)(Control_Unit[Label][0]);// 误差限幅标志
  Controler->Integrate_Limit_Flag=(uint8)(Control_Unit[Label][1]);// 积分限幅标志
  Controler->Integrate_Separation_Flag=(uint8)(Control_Unit[Label][2]);// integrateseparation标志
  Controler->Expect=Control_Unit[Label][3];// expect
  Controler->FeedBack=Control_Unit[Label][4];// feedback
  Controler->Err=Control_Unit[Label][5];// 6偏
  Controler->Last_Err=Control_Unit[Label][6];// 上次误差
  Controler->Err_Max=Control_Unit[Label][7];// 误差最大值
  Controler->Integrate_Separation_Err=Control_Unit[Label][8];// integrateseparationERR
  Controler->Integrate=Control_Unit[Label][9];// integrate
  Controler->Integrate_Max=Control_Unit[Label][10];// integrate最大值
  Controler->Kp=Control_Unit[Label][11];// KP
  Controler->Ki=Control_Unit[Label][12];// KI
  Controler->Kd=Control_Unit[Label][13];// KD
  Controler->Control_OutPut=Control_Unit[Label][14];// 控制退出PUT
  Controler->Last_Control_OutPut=Control_Unit[Label][15];// 上次控制输出
  Controler->Control_OutPut_Limit=Control_Unit[Label][16];// 控制输出限幅
  Controler->Scale_Kp=Control_Unit[Label][17];
  Controler->Scale_Ki=Control_Unit[Label][18];
  Controler->Scale_Kd=Control_Unit[Label][19];
  Controler->label=Label;
  Controler->s1=0;
  Controler->s2=0;
  Controler->s3=0;
  Controler->n=0.005;
  Controler->auto_flag=0;
  Controler->lastExpect=0;
}

void Total_PID_Init(void)
{
 PID_Init(&Total_Controler.Pitch_Angle_Control,Pitch_Angle_Controler);
 PID_Init(&Total_Controler.Pitch_Gyro_Control,Pitch_Gyro_Controler);
 PID_Init(&Total_Controler.Speed_Control,Speed_Controler);
 PID_Init(&Total_Controler.Roll_Compensate_Control,Roll_Compensate_Controler);
 PID_Init(&Total_Controler.Cal_Curvature_Control,Cal_Curvature_Controler);
 PID_Init(&Total_Controler.Turn_Gyro_Control,Turn_Gyro_Controler);
 PID_Init(&Total_Controler.Bridge_yaw_Control,Bridge_yaw_Controler);

 Set_Cutoff_Frequency(250, 20 ,&Control_Device_Err_LPF_Parameter);
 //Set_Cutoff_Frequency(50, 30,&Control_Device_Div_LPF_Parameter_For_y_Gyro);
 //Set_Cutoff_Frequency(500,120,&Control_Device_Div_LPF_Parameter_For_Gyro);

}

float Control_Device_LPF(float curr_inputer,Butter_BufferData *Buffer,Butter_Parameter *Parameter)
{
    /*************************************************
  Function: PID_Control()
  Description: 执行PID控制
  Input: null
  Output: null
  Return: null
  Others: null
  *************************************************/
  /* 取x(n) */
  Buffer->Input_Butter[2]=curr_inputer;
    /*************************************************
  Function: PID_Control()
  Description: 执行PID控制
  Input: null
  Output: null
  Return: null
  Others: null
  *************************************************/
  Buffer->Output_Butter[2]=
    Parameter->b[0] * Buffer->Input_Butter[2]
      +Parameter->b[1] * Buffer->Input_Butter[1]
    +Parameter->b[2] * Buffer->Input_Butter[0]
          -Parameter->a[1] * Buffer->Output_Butter[1]
            -Parameter->a[2] * Buffer->Output_Butter[0];
    /*************************************************
  Function: PID_Control()
  Description: 执行PID控制
  Input: null
  Output: null
  Return: null
  Others: null
  *************************************************/
  Buffer->Input_Butter[0]=Buffer->Input_Butter[1];
  Buffer->Input_Butter[1]=Buffer->Input_Butter[2];
    /*************************************************
  Function: PID_Control()
  Description: 执行PID控制
  Input: null
  Output: null
  Return: null
  Others: null
  *************************************************/
  Buffer->Output_Butter[0]=Buffer->Output_Butter[1];
  Buffer->Output_Butter[1]=Buffer->Output_Butter[2];
  return (Buffer->Output_Butter[2]);
}

/*************************************************
Function: PID_Control()
Description: 执行PID控制
Input: null
Output: null
Return: null
Others: null
*************************************************/

float PID_Control(PID_Controler *Controler)
{
  float controller_dt=0;
  Test_Period(&Controler->PID_Controller_Dt);
  controller_dt=Controler->PID_Controller_Dt.Time_Delta/1000.0;
  if(controller_dt<0.001) return 0;
  /* 偏 */
  Controler->Last_Err=Controler->Err;// 当前误差
  Controler->Err=Controler->Expect-Controler->FeedBack;// feedback
  if(Controler->Err_Limit_Flag==1)// 误差限幅标志
  {
    if(Controler->Err>=Controler->Err_Max)   Controler->Err= Controler->Err_Max;
    if(Controler->Err<=-Controler->Err_Max)  Controler->Err=-Controler->Err_Max;
  }
    /*************************************************
  Function: PID_Control_Div_LPF()
  Description: 执行PID控制DIVLPF
  Input: null
  Output: null
  Return: null
  Others: null
  *************************************************/
  if(Controler->Integrate_Separation_Flag==1)// integrateseparation标志
  {
    if(ABS(Controler->Err)<=Controler->Integrate_Separation_Err)
      Controler->Integrate+=Controler->Scale_Ki*Controler->Ki*Controler->Err*controller_dt;
  }
  else
  {
    Controler->Integrate+=Controler->Scale_Ki*Controler->Ki*Controler->Err*controller_dt;
  }
    /*************************************************
  Function: PID_Control_Div_LPF()
  Description: 执行PID控制DIVLPF
  Input: null
  Output: null
  Return: null
  Others: null
  *************************************************/
  if(Controler->Integrate_Limit_Flag==1)// 积分限幅标志
  {
    if(Controler->Integrate>=Controler->Integrate_Max)
      Controler->Integrate=Controler->Integrate_Max;
    if(Controler->Integrate<=-Controler->Integrate_Max)
      Controler->Integrate=-Controler->Integrate_Max ;
  }
  /* 执行PID控制DIVLPF */
  Controler->Last_Control_OutPut=Controler->Control_OutPut;// 控制OUTPUT
  Controler->Control_OutPut=Controler->Scale_Kp*Controler->Kp*Controler->Err// 控制退出PUT
    +Controler->Integrate// integrate
      +Controler->Kd*(Controler->Err-Controler->Last_Err);// 执行PID控制DIVLPF
  /* 薹 */
  if(Controler->Control_OutPut>=Controler->Control_OutPut_Limit)
    Controler->Control_OutPut=Controler->Control_OutPut_Limit;
  if(Controler->Control_OutPut<=-Controler->Control_OutPut_Limit)
    Controler->Control_OutPut=-Controler->Control_OutPut_Limit;
  /* 执行PID控制DIVLPF */
  return Controler->Control_OutPut;
}

/*************************************************
Function: PID_Control_Div_LPF()
Description: 执行PID控制DIVLPF
Input: null
Output: null
Return: null
Others: null
*************************************************/
float PID_Control_Div_LPF(PID_Controler *Controler)
{
  int16  i=0;
  float tempa,tempb,tempc,max,min;// 最小值
  float controller_dt=0;
  /* 偏 */
  Controler->Last_Err=Controler->Err;// 当前误差
  Controler->Err=Controler->Expect-Controler->FeedBack;// feedback
  Controler->Dis_Err=IMU.data.gx_a;// GXA

  /******************************************/
  // PID控制说明
//  tempa=Controler->Pre_Last_Dis_Err_LPF;
//  tempb=Controler->Last_Dis_Err_LPF;
//  tempc=Controler->Dis_Err;
//  max = tempa > tempb ? tempa:tempb;
//  max = max > tempc ? max:tempc;
//  min = tempa < tempb ? tempa:tempb;
//  min = min < tempc ? min:tempc;
//  if(tempa > min && tempa < max)    Controler->Dis_Err = tempa;
//  if(tempb > min  && tempb < max )  Controler->Dis_Err = tempb;
//  if(tempc > min  &&  tempc < max)  Controler->Dis_Err = tempc;
//  Controler->Pre_Last_Dis_Err_LPF = Controler->Last_Dis_Err_LPF;
//  Controler->Last_Dis_Err_LPF = Controler->Dis_Err;
  /*****************************************/

  for(i=4;i>0;i--)// I
  {
    Controler->Dis_Error_History[i]=Controler->Dis_Error_History[i-1];
  }
  Controler->Dis_Error_History[0]=Control_Device_LPF(Controler->Dis_Err,
                                                     &Controler->Control_Device_LPF_Buffer,
                                                     &Control_Device_Div_LPF_Parameter_For_Angle);// PID控制说明

  if(Controler->Err_Limit_Flag==1)// 误差限幅标志
  {
    if(Controler->Err>=Controler->Err_Max)   Controler->Err= Controler->Err_Max;
    if(Controler->Err<=-Controler->Err_Max)  Controler->Err=-Controler->Err_Max;
  }
    /*************************************************
  Function: PID_Control_Err_LPF()
  Description: 执行PID控制ERRLPF
  Input: null
  Output: null
  Return: null
  Others: null
  *************************************************/
  if(Controler->Integrate_Separation_Flag==1)// integrateseparation标志
  {
    if(ABS(Controler->Err)<=Controler->Integrate_Separation_Err)
      Controler->Integrate+=Controler->Scale_Ki*Controler->Ki*Controler->Err*controller_dt;
  }
  else
  {
    Controler->Integrate+=Controler->Scale_Ki*Controler->Ki*Controler->Err*controller_dt;
  }
    /*************************************************
  Function: PID_Control_Err_LPF()
  Description: 执行PID控制ERRLPF
  Input: null
  Output: null
  Return: null
  Others: null
  *************************************************/
  if(Controler->Integrate_Limit_Flag==1)// 积分限幅标志
  {
    if(Controler->Integrate>=Controler->Integrate_Max)
      Controler->Integrate=Controler->Integrate_Max;
    if(Controler->Integrate<=-Controler->Integrate_Max)
      Controler->Integrate=-Controler->Integrate_Max ;
  }
  /* 执行PID控制ERRLPF */
  Controler->Last_Control_OutPut=Controler->Control_OutPut;// 控制OUTPUT
  Controler->Control_OutPut=Controler->Scale_Kp*Controler->Kp*Controler->Err// 控制退出PUT
    +Controler->Integrate// integrate
      // +Controler->Kd*Controler->Dis_Err;
      +Controler->Kd*Controler->Dis_Error_History[0]*Controler->Scale_Kd;// scaleKD
  /* 薹 */
  if(Controler->Control_OutPut>=Controler->Control_OutPut_Limit)
    Controler->Control_OutPut=Controler->Control_OutPut_Limit;
  if(Controler->Control_OutPut<=-Controler->Control_OutPut_Limit)
    Controler->Control_OutPut=-Controler->Control_OutPut_Limit;
  /* 执行PID控制ERRLPF */
  return Controler->Control_OutPut;
}

/*************************************************
Function: PID_Control_Err_LPF()
Description: 执行PID控制ERRLPF
Input: null
Output: null
Return: null
Others: null
*************************************************/
float PID_Control_Err_LPF(PID_Controler *Controler)
{
  float controller_dt=0;
  Test_Period(&Controler->PID_Controller_Dt);
  controller_dt=Controler->PID_Controller_Dt.Time_Delta/1000.0;
  if(controller_dt<0.001) return 0;
  /* 偏 */
  Controler->Last_Err=Controler->Err;// 当前误差
  Controler->Err=Controler->Expect-Controler->FeedBack;// feedback
  Controler->Dis_Err=Controler->Err-Controler->Last_Err;// lastERR

  Controler->Last_Err_LPF=Controler->Err_LPF;
  Controler->Err_LPF=Control_Device_LPF(Controler->Err,
                                        &Controler->Control_Device_LPF_Buffer,
                                        &Control_Device_Err_LPF_Parameter);// PID控制说明

  Controler->Dis_Err_LPF=Controler->Err_LPF-Controler->Last_Err_LPF;// lastERRLPF

  if(Controler->Err_Limit_Flag==1)// 误差限幅标志
  {
    if(Controler->Err_LPF>=Controler->Err_Max)   Controler->Err_LPF= Controler->Err_Max;
    if(Controler->Err_LPF<=-Controler->Err_Max)  Controler->Err_LPF=-Controler->Err_Max;
  }
    /* PID控制说明 */
  if(Controler->Integrate_Separation_Flag==1)// integrateseparation标志
  {
    if(ABS(Controler->Err_LPF)<=Controler->Integrate_Separation_Err)
      Controler->Integrate+=Controler->Scale_Ki
                           *Controler->Ki
                           *Controler->Err_LPF*controller_dt;
  }
  else
  {
      Controler->Integrate+=Controler->Scale_Ki
                           *Controler->Ki
                           *Controler->Err_LPF*controller_dt;
  }
    /* PID控制说明 */
  if(Controler->Integrate_Limit_Flag==1)// 积分限幅标志
  {
    if(Controler->Integrate>=Controler->Integrate_Max)
      Controler->Integrate=Controler->Integrate_Max;
    if(Controler->Integrate<=-Controler->Integrate_Max)
      Controler->Integrate=-Controler->Integrate_Max ;
  }
  /* PID控制说明 */
  Controler->Last_Control_OutPut=Controler->Control_OutPut;// 控制OUTPUT
  Controler->Control_OutPut=Controler->Scale_Kp*Controler->Kp*Controler->Err_LPF// 控制退出PUT
    +Controler->Integrate// integrate
      +Controler->Scale_Kd*Controler->Kd*Controler->Dis_Err_LPF;// DISERRLPF
  /* 薹 */
  if(Controler->Control_OutPut>=Controler->Control_OutPut_Limit)
    Controler->Control_OutPut=Controler->Control_OutPut_Limit;
  if(Controler->Control_OutPut<=-Controler->Control_OutPut_Limit)
    Controler->Control_OutPut=-Controler->Control_OutPut_Limit;
  /* PID控制说明 */
  return Controler->Control_OutPut;
}




/* PID控制说明 */
float Differential_Forward_PID_Control_Div_LPF(PID_Controler *Controler)// differentialforwardPID控制DIVLPF
{
  int16  i=0;
  float tempa,tempb,tempc,max,min;// 最小值
  float controller_dt=0;
  Test_Period(&Controler->PID_Controller_Dt);
  controller_dt=Controler->PID_Controller_Dt.Time_Delta/1000.0;
  if(controller_dt<0.001) return 0;
  /* 偏 */
  Controler->Last_Err=Controler->Err;// 当前误差
  Controler->Err=Controler->Expect-Controler->FeedBack;// feedback
  Controler->Dis_Err=-(Controler->FeedBack-Controler->Last_FeedBack);// DISERR
  Controler->Last_FeedBack=Controler->FeedBack;// feedback
  /******************************************/
  // PID控制说明
  tempa=Controler->Pre_Last_Dis_Err_LPF;
  tempb=Controler->Last_Dis_Err_LPF;
  tempc=Controler->Dis_Err;
  max = tempa > tempb ? tempa:tempb;
  max = max > tempc ? max:tempc;
  min = tempa < tempb ? tempa:tempb;
  min = min < tempc ? min:tempc;
  if(tempa > min && tempa < max)    Controler->Dis_Err = tempa;
  if(tempb > min  && tempb < max )  Controler->Dis_Err = tempb;
  if(tempc > min  &&  tempc < max)  Controler->Dis_Err = tempc;
  Controler->Pre_Last_Dis_Err_LPF = Controler->Last_Dis_Err_LPF;
  Controler->Last_Dis_Err_LPF = Controler->Dis_Err;
  /*****************************************/

  for(i=4;i>0;i--)// I
  {
    Controler->Dis_Error_History[i]=Controler->Dis_Error_History[i-1];
  }
  Controler->Dis_Error_History[0]=Control_Device_LPF(Controler->Dis_Err,
                                                     &Controler->Control_Device_LPF_Buffer,
                                                     &Control_Device_Div_LPF_Parameter);// PID控制说明

  if(Controler->Err_Limit_Flag==1)// 误差限幅标志
  {
    if(Controler->Err>=Controler->Err_Max)   Controler->Err= Controler->Err_Max;
    if(Controler->Err<=-Controler->Err_Max)  Controler->Err=-Controler->Err_Max;
  }
    /*************************************************
  Function: PID_Control_Div_LPF_For_Gyro()
  Description: 执行PID控制DIVLPFFOR陀螺仪
  Input: null
  Output: null
  Return: null
  Others: null
  *************************************************/
  if(Controler->Integrate_Separation_Flag==1)// integrateseparation标志
  {
    if(ABS(Controler->Err)<=Controler->Integrate_Separation_Err)
      Controler->Integrate+=Controler->Scale_Ki*Controler->Ki*Controler->Err*controller_dt;
  }
  else
  {
    Controler->Integrate+=Controler->Scale_Ki*Controler->Ki*Controler->Err*controller_dt;
  }
    /*************************************************
  Function: PID_Control_Div_LPF_For_Gyro()
  Description: 执行PID控制DIVLPFFOR陀螺仪
  Input: null
  Output: null
  Return: null
  Others: null
  *************************************************/
  if(Controler->Integrate_Limit_Flag==1)// 积分限幅标志
  {
    if(Controler->Integrate>=Controler->Integrate_Max)
      Controler->Integrate=Controler->Integrate_Max;
    if(Controler->Integrate<=-Controler->Integrate_Max)
      Controler->Integrate=-Controler->Integrate_Max ;
  }
  /* 执行PID控制DIVLPFFOR陀螺仪 */
  Controler->Last_Control_OutPut=Controler->Control_OutPut;// 控制OUTPUT
  Controler->Control_OutPut=Controler->Scale_Kp*Controler->Kp*Controler->Err// 控制退出PUT
    +Controler->Integrate// integrate
      // +Controler->Kd*Controler->Dis_Err;
      +Controler->Kd*Controler->Dis_Error_History[0];// DISerrorhistory
  /* 薹 */
  if(Controler->Control_OutPut>=Controler->Control_OutPut_Limit)
    Controler->Control_OutPut=Controler->Control_OutPut_Limit;
  if(Controler->Control_OutPut<=-Controler->Control_OutPut_Limit)
    Controler->Control_OutPut=-Controler->Control_OutPut_Limit;
  /* 执行PID控制DIVLPFFOR陀螺仪 */
  return Controler->Control_OutPut;
}


/*************************************************
Function: PID_Control_Div_LPF_For_Gyro()
Description: 执行PID控制DIVLPFFOR陀螺仪
Input: null
Output: null
Return: null
Others: null
*************************************************/
float PID_Control_Div_LPF_For_Gyro(PID_Controler *Controler)
{
  int16  i=0;
  float tempa,tempb,tempc,max,min;// 最小值
  float controller_dt=0;
  Test_Period(&Controler->PID_Controller_Dt);
  controller_dt=Controler->PID_Controller_Dt.Time_Delta/1000.0;
  if(controller_dt<0.001) return 0;
  /* 偏 */
  Controler->Pre_Last_Err=Controler->Last_Err;// 上次误差
  Controler->Last_Err=Controler->Err;// 当前误差
  Controler->Err=Controler->Expect-Controler->FeedBack;// feedback
  Controler->Dis_Err=(Controler->Err-Controler->Pre_Last_Err);// DISERR
  /******************************************/
  // PID控制说明
  tempa=Controler->Pre_Last_Dis_Err_LPF;
  tempb=Controler->Last_Dis_Err_LPF;
  tempc=Controler->Dis_Err;
  max = tempa > tempb ? tempa:tempb;
  max = max > tempc ? max:tempc;
  min = tempa < tempb ? tempa:tempb;
  min = min < tempc ? min:tempc;
  if(tempa > min && tempa < max)    Controler->Dis_Err = tempa;
  if(tempb > min  && tempb < max )  Controler->Dis_Err = tempb;
  if(tempc > min  &&  tempc < max)  Controler->Dis_Err = tempc;
  Controler->Pre_Last_Dis_Err_LPF = Controler->Last_Dis_Err_LPF;
  Controler->Last_Dis_Err_LPF = Controler->Dis_Err;
  /*****************************************/
  for(i=4;i>0;i--)// I
  {
    Controler->Dis_Error_History[i]=Controler->Dis_Error_History[i-1];
  }
  Controler->Dis_Error_History[0]=Control_Device_LPF(Controler->Dis_Err,
                                                     &Controler->Control_Device_LPF_Buffer,
                                                     &Control_Device_Div_LPF_Parameter_For_Gyro);// PID控制说明
  Controler->Dis_Error_History[0]=constrain_float(Controler->Dis_Error_History[0],-500,500);// DISerrorhistory
  Controler->Adaptable_Kd=Controler->Kd*(1+Controler->Dis_Error_History[0]/500);// adaptableKD

  if(Controler->Err_Limit_Flag==1)// 误差限幅标志
  {
    if(Controler->Err>=Controler->Err_Max)   Controler->Err= Controler->Err_Max;
    if(Controler->Err<=-Controler->Err_Max)  Controler->Err=-Controler->Err_Max;
  }
    /*************************************************
  Function: PID_Integrate_Reset()
  Description: 设置PIDintegratereset
  Input: null
  Output: null
  Return: null
  Others: null
  *************************************************/
  if(Controler->Integrate_Separation_Flag==1)// integrateseparation标志
  {
    if(ABS(Controler->Err)<=Controler->Integrate_Separation_Err)
      Controler->Integrate+=Controler->Scale_Ki*Controler->Ki*Controler->Err*controller_dt;
  }
  else
  {
    Controler->Integrate+=Controler->Scale_Ki*Controler->Ki*Controler->Err*controller_dt;
  }
    /*************************************************
  Function: PID_Integrate_Reset()
  Description: 设置PIDintegratereset
  Input: null
  Output: null
  Return: null
  Others: null
  *************************************************/
  if(Controler->Integrate_Limit_Flag==1)// 积分限幅标志
  {
    if(Controler->Integrate>=Controler->Integrate_Max)
      Controler->Integrate=Controler->Integrate_Max;
    if(Controler->Integrate<=-Controler->Integrate_Max)
      Controler->Integrate=-Controler->Integrate_Max ;
  }
  /* 设置PIDintegratereset */
  Controler->Last_Control_OutPut=Controler->Control_OutPut;// 控制OUTPUT
  Controler->Control_OutPut=Controler->Scale_Kp*Controler->Kp*Controler->Err// 控制退出PUT
    +Controler->Integrate// integrate
      // +Controler->Kd*Controler->Dis_Err;
      // 设置PIDintegratereset
      +Controler->Adaptable_Kd*Controler->Dis_Error_History[0];// DISerrorhistory
  /* 薹 */
  if(Controler->Control_OutPut>=Controler->Control_OutPut_Limit)
    Controler->Control_OutPut=Controler->Control_OutPut_Limit;
  if(Controler->Control_OutPut<=-Controler->Control_OutPut_Limit)
    Controler->Control_OutPut=-Controler->Control_OutPut_Limit;
  /* 设置PIDintegratereset */
  return Controler->Control_OutPut;
}

/*************************************************
Function: PID_Integrate_Reset()
Description: 设置PIDintegratereset
Input: null
Output: null
Return: null
Others: null
*************************************************/
void  PID_Integrate_Reset(PID_Controler *Controler)  {Controler->Integrate=0.0f;}
void Take_Off_Reset(void)
{
//  //PID_Integrate_Reset(&Total_Controler.Roll_Gyro_Control);
//  PID_Integrate_Reset(&Total_Controler.Roll_Angle_Control);
//  PID_Integrate_Reset(&Total_Controler.Lateral_Speed_Control);
//  PID_Integrate_Reset(&Total_Controler.Servo_Control);
//  PID_Integrate_Reset(&Total_Controler.Movement_Speed_Control);
//  PID_Integrate_Reset(&Total_Controler.Cal_Curvature_Control);
//  PID_Integrate_Reset(&Total_Controler.Lateral_Position_Control);
}




/* 习PID */

float NL_KP(float e)// 双筋函終P
{
    return 1100-(900/(powf(E,e/200)+powf(E,-e/200)));
}

// float NL_KI(float e)//双筋函終I
//{
//    return 10+(80/(powf(E,e/100)+powf(E,-e/100)));
//}
float NL_KI(float e)// 双筋函終I
{
    return 200-(400/(powf(E,e/180)+powf(E,-e/180)));
}

float NL_KI2(float e)// 双筋函終I
{
    return 260-(400/(powf(E,e/180)+powf(E,-e/180)));
}


float NL_KD(float e)// PID控制说明
{
    return 100-(80*(powf(E,e/60)-powf(E,-e/60))/(powf(E,e/60)+powf(E,-e/60)));
}

int16_t Sign1(float Input)// sign1
{
  int16_t output=0;
  if(Input>0) output=1;
  else if(Input<0) output=-1;
  else output=0;
  return output;
}

int16_t Zu0(float a,float b,float c,float d)
{
    uint16 Z0=(a-b)/(c-d);
    return Sign1(Z0);
}


// 习PID
//float PID_Control_NL_AUTO(PID_Controler *Controler)
//{
//  int16  i=0;
// PID控制说明
//  float controller_dt=0;
//  Test_Period(&Controler->PID_Controller_Dt);
//  controller_dt=Controler->PID_Controller_Dt.Time_Delta/1000.0;
//  if(controller_dt<0.001) return 0;
// 偏
// PID控制说明
// PID控制说明
//
// PID控制说明
//  {
//      Controler->Dis_Err=IMU.data.gx_a;
//  }
////  else if(Controler->label==Roll_Gyro_Controler)
////  {
////      Controler->Dis_Err=ESO_Pitch.z2;
////  }
//  else
//  {
// PID控制说明
//  }
//  /******************************************/
// PID控制说明
//  tempa=Controler->Pre_Last_Dis_Err_LPF;
//  tempb=Controler->Last_Dis_Err_LPF;
//  tempc=Controler->Dis_Err;
//  max = tempa > tempb ? tempa:tempb;
//  max = max > tempc ? max:tempc;
//  min = tempa < tempb ? tempa:tempb;
//  min = min < tempc ? min:tempc;
//  if(tempa > min && tempa < max)    Controler->Dis_Err = tempa;
//  if(tempb > min  && tempb < max )  Controler->Dis_Err = tempb;
//  if(tempc > min  &&  tempc < max)  Controler->Dis_Err = tempc;
//  Controler->Pre_Last_Dis_Err_LPF = Controler->Last_Dis_Err_LPF;
//  Controler->Last_Dis_Err_LPF = Controler->Dis_Err;
//  /*****************************************/
//
// PID控制说明
//  {
//    Controler->Dis_Error_History[i]=Controler->Dis_Error_History[i-1];
//  }
//  Controler->Dis_Error_History[0]=Control_Device_LPF(Controler->Dis_Err,
//                                                     &Controler->Control_Device_LPF_Buffer,
// PID控制说明
//
// PID控制说明
//  float ss1=Controler->s1;
//  float ss2=Controler->s2;
//  float ss3=Controler->s3;
//  Controler->s1=Controler->Err*NL_KP(Controler->Err);
//  Controler->s2=(Controler->Err+Controler->Last_Err)*NL_KI(Controler->Err);
//  Controler->s3= Controler->Dis_Error_History[0]*NL_KD( Controler->Err);
//
//
//
// if(Controler->auto_flag==1)
//  {
// PID控制说明
//     // Zu0(Controler->Expect,Last_Roll_Gyro_Control_Expect,Controler->Last_Control_OutPut,Controler->Pre_Last_Control_OutPut);
//
// PID控制说明
//    //  Zu0(Controler->Expect,Last_Roll_Gyro_Control_Expect,Controler->Last_Control_OutPut,Controler->Pre_Last_Control_OutPut);
//
// PID控制说明
//    //  Zu0(Controler->Expect,Last_Roll_Gyro_Control_Expect,Controler->Last_Control_OutPut,Controler->Pre_Last_Control_OutPut);
//
//
// 执行PID舵机控制
//      float temp=Controler->Kp+Controler->Ki+Controler->Kd;
//      Controler->Kp=Controler->Kp/temp;
//      Controler->Ki=Controler->Ki/temp;
//      Controler->Kd=Controler->Kd/temp;
//  }
//
//
// 执行PID舵机控制
// 执行PID舵机控制
// 执行PID舵机控制
//  Controler->Control_OutPut=
// Controler->Scale_Kp*Controler->Kp*Controler->s1
// +Controler->Scale_Ki*Controler->Ki*Controler->s2
// 执行PID舵机控制
// 薹
//  if(Controler->Control_OutPut>=Controler->Control_OutPut_Limit)
//    Controler->Control_OutPut=Controler->Control_OutPut_Limit;
//  if(Controler->Control_OutPut<=-Controler->Control_OutPut_Limit)
//    Controler->Control_OutPut=-Controler->Control_OutPut_Limit;
// 执行PID舵机控制
//  return Controler->Control_OutPut;
//}










float PID_Servo_Control(PID_Controler *Controler)
{
//  float controller_dt=0;
//  Test_Period(&Controler->PID_Controller_Dt);
//  controller_dt=Controler->PID_Controller_Dt.Time_Delta/1000.0;
//  if(controller_dt<0.001) return 0;
  /* 偏 */
  Controler->Last_Err=Controler->Err;// 当前误差
// PID控制说明
// PID控制说明
//  {
//    if(Controler->Err>=Controler->Err_Max)   Controler->Err= Controler->Err_Max;
//    if(Controler->Err<=-Controler->Err_Max)  Controler->Err=-Controler->Err_Max;
//  }
// 执行PID控制DIVLPFFOR陀螺仪2
// 执行PID控制DIVLPFFOR陀螺仪2
//  {
//    if(ABS(Controler->Err)<=Controler->Integrate_Separation_Err)
//      Controler->Integrate+=Controler->Scale_Ki*Controler->Ki;//*************************************************
Function: PID_Control_Div_LPF_For_Gyro2()
Description: 执行PID控制DIVLPFFOR陀螺仪2
Input: null
Output: null
Return: null
Others: null
*************************************************/
  Controler->Last_Control_OutPut=Controler->Control_OutPut;// 控制OUTPUT
  Controler->Control_OutPut=Controler->Scale_Kp*Controler->Kp*Controler->Err// 控制退出PUT
    // +Controler->Integrate
      +Controler->Kd*Controler->Scale_Kd*((Controler->Err-Controler->Last_Err)*0.5+(Controler->Err*0.5));// PID控制说明
  /* 薹 */
  if(Controler->Control_OutPut>=Controler->Control_OutPut_Limit)
    Controler->Control_OutPut=Controler->Control_OutPut_Limit;
  if(Controler->Control_OutPut<=-Controler->Control_OutPut_Limit)
    Controler->Control_OutPut=-Controler->Control_OutPut_Limit;
  /* 执行PID控制DIVLPFFOR陀螺仪2 */
  return Controler->Control_OutPut;
}





/********************/
float PID_Control_Div_LPF_For_Gyro2(PID_Controler *Controler)
{
//  int16  i=0;
// PID控制说明
//  float controller_dt=0;
//  Test_Period(&Controler->PID_Controller_Dt);
//  controller_dt=Controler->PID_Controller_Dt.Time_Delta/1000.0;
//  if(controller_dt<0.001) return 0;
  /* 偏 */
  Controler->Pre_Last_Err=Controler->Last_Err;// 上次误差
  Controler->Last_Err=Controler->Err;// 当前误差
  Controler->Err=Controler->Expect-Controler->FeedBack;// feedback
  Controler->Dis_Err=(Controler->Err-Controler->Pre_Last_Err);// DISERR
//  /******************************************/
// PID控制说明
//  tempa=Controler->Pre_Last_Dis_Err_LPF;
//  tempb=Controler->Last_Dis_Err_LPF;
//  tempc=Controler->Dis_Err;
//  max = tempa > tempb ? tempa:tempb;
//  max = max > tempc ? max:tempc;
//  min = tempa < tempb ? tempa:tempb;
//  min = min < tempc ? min:tempc;
//  if(tempa > min && tempa < max)    Controler->Dis_Err = tempa;
//  if(tempb > min  && tempb < max )  Controler->Dis_Err = tempb;
//  if(tempc > min  &&  tempc < max)  Controler->Dis_Err = tempc;
//  Controler->Pre_Last_Dis_Err_LPF = Controler->Last_Dis_Err_LPF;
//  Controler->Last_Dis_Err_LPF = Controler->Dis_Err;
//  /*****************************************/
// PID控制说明
//  {
//    Controler->Dis_Error_History[i]=Controler->Dis_Error_History[i-1];
//  }
//  Controler->Dis_Error_History[0]=Control_Device_LPF(Controler->Dis_Err,
//                                                     &Controler->Control_Device_LPF_Buffer,
// PID控制说明
  Controler->Dis_Error_History[0]=(Controler->Err-Controler->Last_Err);// DISerrorhistory
  if(Controler->Dis_Error_History[0]>25)Controler->Dis_Error_History[0]=25;
  if(Controler->Dis_Error_History[0]<-25)Controler->Dis_Error_History[0]=-25;
  // PID控制说明

  if(Controler->Err_Limit_Flag==1)// 误差限幅标志
  {
    if(Controler->Err>=Controler->Err_Max)   Controler->Err= Controler->Err_Max;
    if(Controler->Err<=-Controler->Err_Max)  Controler->Err=-Controler->Err_Max;
  }
    /* PID控制说明 */
  if(Controler->Integrate_Separation_Flag==1)// integrateseparation标志
  {
    if(ABS(Controler->Err)<=Controler->Integrate_Separation_Err)
      Controler->Integrate+=Controler->Scale_Ki*Controler->Ki*Controler->Err;/      /* PID控制说明 */
  if(Controler->Integrate_Limit_Flag==1)// 积分限幅标志
  {
    if(Controler->Integrate>=Controler->Integrate_Max)
      Controler->Integrate=Controler->Integrate_Max;
    if(Controler->Integrate<=-Controler->Integrate_Max)
      Controler->Integrate=-Controler->Integrate_Max ;
  }
  /* KDfuzzyoptimized */
  Controler->Last_Control_OutPut=Controler->Control_OutPut;// 控制OUTPUT
  Controler->Control_OutPut=Controler->Scale_Kp*Controler->Kp*Controler->Err// 控制退出PUT
    +Controler->Integrate// integrate
      // +Controler->Scale_Kd*Controler->Adaptable_Kd*Controler->Dis_Err;
      // KDfuzzyoptimized
      // KDfuzzyoptimized
  +Controler->Scale_Kd*Controler->Kd*Controler->Dis_Error_History[0];// DISerrorhistory
  // KDfuzzyoptimized
  /* 薹 */
  if(Controler->Control_OutPut>=Controler->Control_OutPut_Limit)
    Controler->Control_OutPut=Controler->Control_OutPut_Limit;
  if(Controler->Control_OutPut<=-Controler->Control_OutPut_Limit)
    Controler->Control_OutPut=-Controler->Control_OutPut_Limit;
  /* KDfuzzyoptimized */
  return Controler->Control_OutPut;
}
#define KD_MAX  160.0f  // D项最大
#define KD_MIN  70.0f  // D项最小
#define E_RANGE 120.0f // E范围

float DFF[5] = {120, 90, 60, 30, 0}; // DFF
uint8_t rule_d[5] = {0, 1, 2, 3, 4};
float UFF[5] = {
        KD_MIN,
        KD_MIN + (KD_MAX-KD_MIN)*0.25f,
        KD_MIN + (KD_MAX-KD_MIN)*0.5f,
        KD_MIN + (KD_MAX-KD_MIN)*0.75f,
        KD_MAX
    };

float Kd_Fuzzy_Optimized(float E0)
{
    float normalized_E = fminf(fabsf(E0), E_RANGE); // 限幅到[0,120]
    float out;
    if (normalized_E >= DFF[0]) {
            out = UFF[rule_d[0]];
        }
        else if (normalized_E <= DFF[4]) {
            out = UFF[rule_d[4]];
        }
        else {
            // 二分查找隶属区间（比顺序查找更快
            uint8_t i = 0;
            while (i < 3 && normalized_E < DFF[i+1]) i++;

            // 线插
            float weight = (DFF[i] - normalized_E) / (DFF[i] - DFF[i+1]);
            out = UFF[rule_d[i]] * weight + UFF[rule_d[i+1]] * (1-weight);
        }

        return out;
}

float PID_Control_Div_LPF2(PID_Controler *Controler)
{
//  int16  i=0;
// PID控制说明
//  float controller_dt=0;
//  Test_Period(&Controler->PID_Controller_Dt);
//  controller_dt=Controler->PID_Controller_Dt.Time_Delta/1000.0;
//  if(controller_dt<0.001) return 0;
  /* 偏 */
  Controler->Pre_Last_Err=Controler->Last_Err;// 上次误差
  Controler->Last_Err=Controler->Err;// 当前误差
//  if(Controler->label==Bridge_yaw_Controler&&IF.bridge==2)
//  {
//      Controler->Err=-bridge_X;
//  }
//  else
//  {
    Controler->Err=Controler->Expect-Controler->FeedBack;// feedback
//  }

    if(Controler->label==Pitch_Angle_Controler)// label
    {
        Controler->Dis_Err=IMU.data.gy_a;
       // Controler->Kp=80;
    }

    else if(Controler->label==Roll_Compensate_Controler)// label
    {
        Controler->Dis_Err=IMU.data.gx_a;
    }
    else if(Controler->label==Bridge_yaw_Controler)// label
    {
        Controler->Dis_Err=-IMU.data.gz_a;
    }
    else if(Controler->label==Turn_Gyro_Controler)// label
    {
        static float temp[3];

//        temp[2]=temp[1];
//        temp[1]=temp[0];
//        temp[0]=Controler->FeedBack;
        Controler->Dis_Err=-(Controler->FeedBack-Controler->Last_FeedBack);
//        Controler->Dis_Err=Controler->Err-Controler->Last_Err;
//        if(IF.bridge)
//        {
//            Controler->Kd=120;
//        }
//        else
//        {
//            Controler->Kd=NL_KD(fabs(Controler->Err));
//        }c

      //  Controler->Kd=120;
    }
    else
    {
        Controler->Dis_Err=(Controler->Err-Controler->Last_Err);
    }


//   if(IF.bridge&&Controler->label==Pitch_Angle_Controler)
//   {
//       Controler->Kd=Roll_Feedforward_Kd;
//   }

   Controler->Integrate+=Controler->Scale_Ki*Controler->Ki*Controler->Err;
      /* 找到Ycoordinate */
//   if(IF.bridge==2&&Controler->label==Turn_Gyro_Controler)
//   {
// 查找Ycoordinate
//       Controler->Control_OutPut=Controler->Scale_Kp*100*Controler->Err//tansing(Controler->Err,1.0,150)
// +Controler->Integrate
//           +Controler->Scale_Kd*100*Controler->Dis_Err;
//   }
    if(IF.bridge>2&&Controler->label==Turn_Gyro_Controler)
   {
       Controler->Last_Control_OutPut=Controler->Control_OutPut;// 控制OUTPUT
       Controler->Control_OutPut=Controler->Scale_Kp*50*Controler->Err//tansing(Controler->Err,1.0,150)
         +Controler->Integrate// integrate
           +Controler->Scale_Kd*50*Controler->Dis_Err;
   }
   else
   {
      Controler->Last_Control_OutPut=Controler->Control_OutPut;// 控制OUTPUT
      Controler->Control_OutPut=Controler->Scale_Kp*Controler->Kp*Controler->Err//tansing(Controler->Err,1.0,150)
        +Controler->Integrate// integrate
          +Controler->Scale_Kd*Controler->Kd*Controler->Dis_Err;
       // 查找Ycoordinate
   }
      /* 薹 */
      if(Controler->Control_OutPut>=Controler->Control_OutPut_Limit)
        Controler->Control_OutPut=Controler->Control_OutPut_Limit;
      if(Controler->Control_OutPut<=-Controler->Control_OutPut_Limit)
        Controler->Control_OutPut=-Controler->Control_OutPut_Limit;
      /* 找到Ycoordinate */
      return Controler->Control_OutPut;
    }


float findYCoordinate(float x1, float y1, float x2, float y2, float a)
{
    if (x1 == x2) {
        return 0;
    }

    // 鐠侊紕鐣婚弬婊呭芳
    float m = (y2 - y1) / (x2 - x1);

    return (m * (a - x1)) + y1;
}

float tsase (float x)
{
//    if(IF.bridge>1)
//    {
//        return 2*(fabs(x)/100)*(fabs(x)/100);
//    }
//    else
//    {
        return (fabs(x)/100)*(fabs(x)/100);
//    }
//    return (10+10*powf((fabs(x)/100),2.4));

}

float tsase2 (float x)
{
//    if(IF.bridge>1)
//    {
//        return 2*(fabs(x)/100)*(fabs(x)/100);
//    }
//    else
//    {
        return 700*(1+(fabs(x)/200));
//    }
//    return (10+10*powf((fabs(x)/100),2.4));

}

float PID_Control_Err_LPF2(PID_Controler *Controler)
{
//  float controller_dt=0;
//  Test_Period(&Controler->PID_Controller_Dt);
//  controller_dt=Controler->PID_Controller_Dt.Time_Delta/1000.0;
//  if(controller_dt<0.001) return 0;
  /* 偏 */
  Controler->Last_Err=Controler->Err;// 当前误差
  Controler->Err=Controler->Expect-Controler->FeedBack;// feedback
  Controler->Dis_Err=Controler->Err-Controler->Last_Err;// lastERR

//  Controler->Last_Err_LPF=Controler->Err_LPF;
//  Controler->Err_LPF=Control_Device_LPF(Controler->Err,
//                                       &Controler->Control_Device_LPF_Buffer,
// PID控制说明
  Controler->Err_LPF=0.9*Controler->Err+0.1* Controler->Last_Err;
  Controler->Dis_Err_LPF=Controler->Err_LPF-Controler->Last_Err_LPF;// lastERRLPF

  if(Controler->Err_Limit_Flag==1)// 误差限幅标志
  {
    if(Controler->Err_LPF>=Controler->Err_Max)   Controler->Err_LPF= Controler->Err_Max;
    if(Controler->Err_LPF<=-Controler->Err_Max)  Controler->Err_LPF=-Controler->Err_Max;
  }
    /* PID控制说明 */
  if(Controler->Integrate_Separation_Flag==1)// integrateseparation标志
  {
    if(ABS(Controler->Err_LPF)<=Controler->Integrate_Separation_Err)
      Controler->Integrate+=Controler->Scale_Ki
                           *Controler->Ki
                           *Controler->Err_LPF;/                           /* PID控制说明 */
  if(Controler->Integrate_Limit_Flag==1)// 积分限幅标志
  {
    if(Controler->Integrate>=Controler->Integrate_Max)
      Controler->Integrate=Controler->Integrate_Max;
    if(Controler->Integrate<=-Controler->Integrate_Max)
      Controler->Integrate=-Controler->Integrate_Max ;
  }
  /* testperiod */
  if(IF.bridge==2)
  {
      Controler->Last_Control_OutPut=Controler->Control_OutPut;// 控制OUTPUT
      Controler->Control_OutPut=Controler->Scale_Kp*600*Controler->Err_LPF// 控制退出PUT
        +Controler->Integrate// integrate
          +Controler->Scale_Kd*40*Controler->Dis_Err_LPF;// DISERRLPF
  }
  else if(IF.bridge>2)
  {
      Controler->Last_Control_OutPut=Controler->Control_OutPut;// 控制OUTPUT
      Controler->Control_OutPut=Controler->Scale_Kp*ANLE_P*Controler->Err_LPF// 控制退出PUT
        +Controler->Integrate// integrate
          +Controler->Scale_Kd*40*Controler->Dis_Err_LPF;// DISERRLPF
  }
  else
  {
          Controler->Last_Control_OutPut=Controler->Control_OutPut;// 控制OUTPUT
          Controler->Control_OutPut=Controler->Scale_Kp*
                  Controler->Kp*
          Controler->Err_LPF// ERRLPF
          +Controler->Integrate// integrate
          +Controler->Scale_Kd*Controler->Kd*Controler->Dis_Err_LPF;// DISERRLPF
  }
  /* 薹 */
  if(Controler->Control_OutPut>=Controler->Control_OutPut_Limit)
    Controler->Control_OutPut=Controler->Control_OutPut_Limit;
  if(Controler->Control_OutPut<=-Controler->Control_OutPut_Limit)
    Controler->Control_OutPut=-Controler->Control_OutPut_Limit;
  /* testperiod */
  return Controler->Control_OutPut;
}
/****************************************************************************************************************/

void Test_Period(Testime *Time_Lab)
{
//  Time_Lab->Last_Time=Time_Lab->Now_Time;
//  Time_Lab->Now_Time=system_getval_ms();
//  Time_Lab->Time_Delta=2;
//  Time_Lab->Time_Delta_INT=(uint16)(Time_Lab->Time_Delta);
}

// 薹
float constrain_float(float amt, float low, float high){
  return ((amt)<(low)?(low):((amt)>(high)?(high):(amt)));
}

int16_t constrain_int16_t(int16_t amt, int16_t low, int16_t high){
  return ((amt)<(low)?(low):((amt)>(high)?(high):(amt)));
}


// PID控制说明
float tansing(float e,float p,float r)// P
{
    float temp=powf(E,-2*p*e/r);
    return (2*r/(1+temp))-r;
}
