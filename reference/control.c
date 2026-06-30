/*
 * control.c
 *
 * Created on: 2023年12月2日
 *      Author: Administrator
 */
#include "control.h"
#include "speed.h"
#include "pid.h"
// 执行陀螺仪控制
float M_ZERO=0;
float change_zero=0;
float Leg_ZERO=18;
float Curvature =0;       // 当前路径曲率
float jump_flag=0;
uint16 leg_time=0;
uint16 leg_time2=0;
float base_Y=40;
float tansing_speed_out();

//struct KFPTypeS    KALMAN_speed;
/*************************************************
Function: Gyro_Control()
Description: 执行陀螺仪控制
Input: null
Output: null
Return: null
Others: null
*************************************************/

// 前
float Last_Roll_Gyro_Control_Expect=0,Roll_Gyro_Control_Expect_Delta=0;
uint16 Roll_Feedforward_Kp=0,Roll_Feedforward_Kd=0;


//float get_zero()
//{
//    if()
//}


void Gyro_Control()
{

        /*************************************************
    Function: Angle_Control()
    Description: 执行角度控制
    Input: null
    Output: null
    Return: null
    Others: null
    *************************************************/
    Total_Controler.Pitch_Gyro_Control.Expect=Total_Controler.Pitch_Angle_Control.Control_OutPut;
        /*************************************************
    Function: Angle_Control()
    Description: 执行角度控制
    Input: null
    Output: null
    Return: null
    Others: null
    *************************************************/
    Total_Controler.Pitch_Gyro_Control.FeedBack=IMU.data.gy_a;
        /*************************************************
    Function: Angle_Control()
    Description: 执行角度控制
    Input: null
    Output: null
    Return: null
    Others: null
    *************************************************/
   PID_Control_Div_LPF_For_Gyro2(&Total_Controler.Pitch_Gyro_Control);
   // PID_Control_Div_LPF(&Total_Controler.Roll_Gyro_Control);
//   Gyro_Control_Expect_Delta=(Total_Controler.Roll_Gyro_Control.Expect-Last_Roll_Gyro_Control_Expect);
//    ast_Roll_Gyro_Control_Expect=Total_Controler.Pitch_Gyro_Control.Expect;
//
//    Total_Controler.Pitch_Gyro_Control.Control_OutPut+=(Roll_Feedforward_Kd*0.1)*Roll_Gyro_Control_Expect_Delta
//       +(Roll_Feedforward_Kp*0.1)*Total_Controler.Roll_Gyro_Control.Expect;
//    Total_Controler.Pitch_Gyro_Control.Control_OutPut=constrain_float(Total_Controler.Pitch_Gyro_Control.Control_OutPut,
//                                                                         -Total_Controler.Pitch_Gyro_Control.Control_OutPut_Limit,
//                                                                         Total_Controler.Pitch_Gyro_Control.Control_OutPut_Limit);

}
//float i=0;
void Angle_Control()
{
    if(angle_Flag)
   // if(1)
    {
        /*************************************************
    Function: Altitude_Control()
    Description: 执行altitude控制
    Input: null
    Output: null
    Return: null
    Others: null
    *************************************************/
      if(IF.bridge>1)
      {
          Total_Controler.Pitch_Angle_Control.Expect=0;
      }
      else
      {
          Total_Controler.Pitch_Angle_Control.Expect=M_ZERO;
      }

        /*************************************************
    Function: Altitude_Control()
    Description: 执行altitude控制
    Input: null
    Output: null
    Return: null
    Others: null
    *************************************************/
    Total_Controler.Pitch_Angle_Control.FeedBack=IMU.angle.pitch_a;
        /*************************************************
    Function: Altitude_Control()
    Description: 执行altitude控制
    Input: null
    Output: null
    Return: null
    Others: null
    *************************************************/
    PID_Control_Div_LPF2(&Total_Controler.Pitch_Angle_Control);
   angle_Flag=0;
    }
}

void Altitude_Control(void)
{
  Angle_Control();// 角度控制
  Gyro_Control();// 陀螺仪控制
}

/*************************************************
Function: Turn_gyro_control()
Description: 执行turn陀螺仪控制
Input: null
Output: null
Return: null
Others: null
*************************************************/
void Turn_gyro_control()
{

        /*************************************************
    Function: Speed_control()
    Description: 执行速度控制
    Input: null
    Output: null
    Return: null
    Others: null
    *************************************************/
    Total_Controler.Turn_Gyro_Control.Expect=Get_Tar_Gyro();
        /*************************************************
    Function: Speed_control()
    Description: 执行速度控制
    Input: null
    Output: null
    Return: null
    Others: null
    *************************************************/
    Total_Controler.Turn_Gyro_Control.FeedBack=-IMU.data.gz_a;
        /*************************************************
    Function: Speed_control()
    Description: 执行速度控制
    Input: null
    Output: null
    Return: null
    Others: null
    *************************************************/
    PID_Control_Div_LPF2(&Total_Controler.Turn_Gyro_Control);// PID控制DIVLPF2

}

/*************************************************
Function: Speed_control()
Description: 执行速度控制
Input: null
Output: null
Return: null
Others: null
*************************************************/
// 执行速度控制
// 思路2.统PID嵌然
void Speed_control()
{
   // if(speed_Flag)
   // {
       // SI.nowSpeed=((motor_value.receive_left_speed_data+(-motor_value.receive_right_speed_data))/2);
        maxSpeed=motor_value.receive_left_speed_data>(-motor_value.receive_right_speed_data)?
                motor_value.receive_left_speed_data:(-motor_value.receive_right_speed_data);
        SI.nowSpeed=KalmanFilter(((motor_value.receive_left_speed_data+(-motor_value.receive_right_speed_data))/2) );



//        SI.varL[2] = SI.varL[1];
//        SI.varL[1] = SI.varL[0];
//
//
//        SI.varR[2] = SI.varR[1];
//        SI.varR[1] = SI.varR[0];
//
//
//        //均值滤波
//        SI.varL[0] = (motor_value.receive_left_speed_data + SI.varL[1] + SI.varL[2]) / 3;
//        SI.varR[0] = ((-motor_value.receive_right_speed_data) + SI.varR[1] + SI.varR[2]) / 3;
//        SI.nowSpeed = (SI.varL[0] + SI.varR[0]) / 2;

        /* 姿态与运动控制说明 */


        Total_Controler.Speed_Control.lastExpect=Total_Controler.Speed_Control.Expect;


        if(IF.smallObstacla)
        {
            Total_Controler.Speed_Control.Expect=SP.smallObstaclasp;
        }
        if(IF.bridge==1)
        {
            Total_Controler.Speed_Control.Expect=SP.brigesp5_1;
        }
        else if(IF.bridge==2)
        {
            Total_Controler.Speed_Control.Expect=SP.brigesp5_2;
        }
        else if(IF.bridge==3)
        {
            Total_Controler.Speed_Control.Expect=SP.brigesp5_3;
        }
        else if(IF.bridge==4)
        {
            Total_Controler.Speed_Control.Expect=SP.brigesp5_4;
        }
        else
        {
          //Total_Controler.Speed_Control.Expect=SI.aimSpeed;
//            if(IF.annulus)
//            {
//                Total_Controler.Speed_Control.Expect=640;
//            }
//            else
            Total_Controler.Speed_Control.Expect=SI.aimSpeed;
        }
        /*************************************************
    Function: roll_control()
    Description: 执行横滚角控制
    Input: null
    Output: null
    Return: null
    Others: null
    *************************************************/
    Total_Controler.Speed_Control.FeedBack=SI.nowSpeed;
        /*************************************************
    Function: roll_control()
    Description: 执行横滚角控制
    Input: null
    Output: null
    Return: null
    Others: null
    *************************************************/
    if(IF.bridge>2)
    {
        Total_Controler.Speed_Control.Control_OutPut_Limit=30;

    }
     if(IF.ramp)
    {
        Total_Controler.Speed_Control.Control_OutPut_Limit=20;
    }
    else
    {
        Total_Controler.Speed_Control.Control_OutPut_Limit=80;
    }

     if(IF.bridge==2)
     {
         Total_Controler.Speed_Control.Integrate_Max=50;
     }
     else
     {
         Total_Controler.Speed_Control.Integrate_Max=25;
     }

    PID_Control_Err_LPF2(&Total_Controler.Speed_Control);
   // speed_Flag=0;
   // }
//    Total_Controler.Speed_Control.Control_OutPut+=0.1*(Total_Controler.Speed_Control.Expect-Total_Controler.Speed_Control.lastExpect);

}


/*************************************************
Function: roll_control()
Description: 执行横滚角控制
Input: null
Output: null
Return: null
Others: null
*************************************************/

void roll_control()
{
        /*************************************************
    Function: tansing_speed_out()
    Description: tansing速度OUT
    Input: null
    Output: null
    Return: null
    Others: null
    *************************************************/
    Total_Controler.Roll_Compensate_Control.Expect=-0.34;
        /*************************************************
    Function: tansing_speed_out()
    Description: tansing速度OUT
    Input: null
    Output: null
    Return: null
    Others: null
    *************************************************/
    Total_Controler.Roll_Compensate_Control.FeedBack=IMU.angle.roll_a;
        /*************************************************
    Function: tansing_speed_out()
    Description: tansing速度OUT
    Input: null
    Output: null
    Return: null
    Others: null
    *************************************************/

    PID_Control_Div_LPF2(&Total_Controler.Roll_Compensate_Control);
}

/*************************************************
Function: tansing_speed_out()
Description: tansing速度OUT
Input: null
Output: null
Return: null
Others: null
*************************************************/

float tansing_speed_out()
{
    float duty=Total_Controler.Speed_Control.Control_OutPut-Total_Controler.Speed_Control.Last_Control_OutPut;
    return  duty*(time_speed)/4+Total_Controler.Speed_Control.Last_Control_OutPut;
}

float b=0;
float a=0;
float c=0;
void Get_aim_leg_xy()
{


// 姿态与运动控制说明
    if(jump_flag==0)
    {
        float last_XLeft,last_XRight;
//        last_YLeft= IKParam.YLeft;
//        last_YRight=IKParam.YRight;
//    IKParam.XLeft =  Leg_ZERO+Total_Controler.Speed_Control.Control_OutPut*0.5+last_XLeft*0.5;
//    IKParam.XRight = Leg_ZERO+Total_Controler.Speed_Control.Control_OutPut*0.5+last_XRight*0.5;
     if(IF.bridge&&a==0)
     {
         a=1;
     }

     if(a==1&&IF.bridge>1)
     {
         leg_time++;
          if(leg_time>1000)
         {
             leg_time=1000;
         }
     }

     if(a==1&&!IF.bridge)
     {
         IKParam.YLeft =  base_Y;
         IKParam.YRight = base_Y;
         Total_Controler.Roll_Compensate_Control.Control_OutPut=0;
         Total_Controler.Speed_Control.Integrate=0;
         a=0;
         leg_time=0;
         b=1;
         leg_time2=0;
     }
     if(b==1)
     {
         leg_time2++;
         if(leg_time2>1100)
         {
             b=0;
         }
     }
//     else
//     {
//         IKParam.YLeft =  40;
//         IKParam.YRight = 40;
//     }
//    IKParam.XLeft =  Leg_ZERO+tansing_speed_out();
//    IKParam.XRight = Leg_ZERO+tansing_speed_out();
//     if(IF.bridge==1&&leg_time<150)
//     {
//         IKParam.XLeft=80;
//         IKParam.XRight=80;
//     }
//     else
//     if(IF.ramp)
//     {
//         IKParam.XLeft=(float)Total_Controler.Cal_Curvature_Control.Kd;
//         IKParam.XRight=(float)Total_Controler.Cal_Curvature_Control.Kd;
//     }
//     else
     {
     last_XRight=IKParam.XRight;
     last_XLeft= IKParam.XLeft;
     IKParam.XLeft =  Leg_ZERO+ Total_Controler.Speed_Control.Control_OutPut;
     IKParam.XRight = Leg_ZERO+ Total_Controler.Speed_Control.Control_OutPut;
//         IKParam.XLeft =  Leg_ZERO+tansing_speed_out();
//         IKParam.XRight = Leg_ZERO+tansing_speed_out();
     IKParam.XLeft  = IKParam.XLeft*0.3+last_XLeft*0.7;
     IKParam.XRight = IKParam.XRight*0.3+last_XRight*0.7;
     }
//    constrain_float(IKParam.XLeft,-40,80);
//    constrain_float(IKParam.XRight,-40,80);

//    if(IKParam.XLeft>80)
//    {
//        change_zero=IKParam.XLeft-80;
//        IKParam.XLeft=80;
//    }
//    else
//    {
//        change_zero=0;
//    }
//    if(IKParam.XLeft<-40)
//    {
//       // change_zero=IKParam.XLeft+40;
//       IKParam.XLeft=-40;
//    }
//




    if(IF.bridge>1)
    {
      IKParam.YLeft  = Speed_Feedforward_Rate-Total_Controler.Roll_Compensate_Control.Control_OutPut;
      IKParam.YRight = Speed_Feedforward_Rate+Total_Controler.Roll_Compensate_Control.Control_OutPut;
    }
    else if(n1==1)
    {
          IKParam.YLeft=70;
          IKParam.YRight=70;
    }
    else if(IF.ramp)
    {
          IKParam.YLeft=Roll_Feedforward_Kp;
          IKParam.YRight=Roll_Feedforward_Kp;
    }
    else
    {

        if(!IF.hengduanroad||!IF.ramp)
        {
            IKParam.YLeft = base_Y;
            IKParam.YRight = base_Y;
        }
    }

    if(IKParam.YLeft>120)  IKParam.YLeft=120;
    if(IKParam.YLeft<40)   IKParam.YLeft=40;
    if(IKParam.YRight>120) IKParam.YRight=120;
    if(IKParam.YRight<40)  IKParam.YRight=40;

    if(IF.bridge==2||n1==1)
    {
        if(IKParam.XRight>95)IKParam.XRight=95;
        if(IKParam.XLeft>95)IKParam.XLeft=95;
    }
    else
    {
        if(IKParam.XRight>60)IKParam.XRight=60;
        if(IKParam.XLeft>60)IKParam.XLeft=60;

    }
        if(IKParam.XRight<-20)IKParam.XRight=-20;
        if(IKParam.XLeft<-20)IKParam.XLeft=-20;
    }





    if(jump_flag==1)
    {
        IKParam.XLeft=Leg_ZERO;
        IKParam.XRight=Leg_ZERO;

        Time_100ms++;
//        if(Time_100ms>0&&Time_100ms<1000)
//        {
//            IKParam.YLeft=40;
//            IKParam.YRight=40;
//           }
        if(Time_100ms>3&&Time_100ms<Total_Controler.Cal_Curvature_Control.Kd)
        {
            IKParam.YLeft=155;
            IKParam.YRight=155;
        }
        if(Time_100ms>Total_Controler.Cal_Curvature_Control.Kd&&Time_100ms<60)
        {

            IKParam.YLeft=base_Y;
            IKParam.YRight=base_Y;
           }
         if(Time_100ms>60)
        {
            IKParam.YLeft=base_Y;
            IKParam.YRight=base_Y;
            Time_100ms=0;
            jump_flag=0;
        }

    }
    // 执行偏航角控制
//    IKParam.XLeft =  20;
//    IKParam.XRight = 20;

    // 执行偏航角控制
//    IKParam.YLeft = 60;
//    IKParam.YRight = 60;
}

// 解玹

void yaw_control()
{
    if(IF.bridge)
    {
      Total_Controler.Bridge_yaw_Control.Expect=bridge_yaw;
    }
//    else if(IF.bridge==2)
//    {
//        Total_Controler.Bridge_yaw_Control.Expect=bridge_X;
//    }
    else
    {
        Total_Controler.Bridge_yaw_Control.Expect=road_yaw;
    }
    Total_Controler.Bridge_yaw_Control.FeedBack=IMU.angle.yaw_a;
    PID_Control_Div_LPF2(&Total_Controler.Bridge_yaw_Control);
}

/*************************************************
Function: Total_Control()
Description: 执行total控制
Input: null
Output: null
Return: null
Others: null
*************************************************/
void Total_Control()
{
// 姿态与运动控制说明
       Altitude_Control();
// 姿态与运动控制说明
       if(speed_Flag)
       {
         //  if(!IF.hengduanroad||!(IF.bridge==5))
         //  {
           Speed_control();
         //  }
           if(IF.bridge>2)
           {
           roll_control();
           }

           Get_aim_leg_xy();
           inverseKinematics();
           speed_Flag=0;
       }
// 获取GETTAR陀螺仪
      // if(!jump_flag)
       {
           if(IF.hengduanroad/*||(IF.bridge==3&&rnum<=3)||IF.bridge==2*/)
           {
           yaw_control();
           }
           else
           {
            Turn_gyro_control();
           }
      }
}




/*************************************************
Function: Get_Tar_Gyro()
Description: 获取GETTAR陀螺仪
Input: null
Output: null
Return: null
Others: null
*************************************************/
float Speed_Feedforward_Output=0;// 速度feedforwardoutput
uint16 Speed_Feedforward_Rate=0.0;// 速度feedforwardrate
float Speed_Feedforward_Delta=0;// 速度feedforwarddelta
float Last_Speed_Target=0;
float Speed_Target=0;
/**********************************/





float Get_Tar_Gyro()
{

    float tempa,tempb,tempc,max,min;// 最小值
    static float Speed,Speed_pre,Speed_pre_pre;// 速度PREPRE
//   /******************************************/
// 执行控制output
//   tempa=Speed_pre_pre;
//    tempb= Speed_pre;
//    tempc=(float)(SI.nowSpeed);
//    max = tempa > tempb ? tempa:tempb;
//    max = max > tempc ? max:tempc;
//    min = tempa < tempb ? tempa:tempb;
//    min = min < tempc ? min:tempc;
//    if(tempa > min && tempa < max)    Speed = tempa;
//   if(tempb > min  && tempb < max )  Speed = tempb;
//    if(tempc > min  &&  tempc < max)  Speed = tempc;
//    Speed_pre_pre = Speed_pre;
//    Speed_pre = Speed;
////    /*****************************************/
    float duty= (Curvature)*((motor_value.receive_left_speed_data+(-motor_value.receive_right_speed_data))/2);
// 执行控制output

//if(duty>600)duty=600;
//if(duty<-600)duty=-600;
        return duty;
}



/* 执行控制output */
void Control_Output()
{
    if(IF.hengduanroad/*||(IF.bridge==3&&rnum<=3)||IF.bridge==2*/)
    {
       SI.motorPWML=Total_Controler.Pitch_Gyro_Control.Control_OutPut-Total_Controler.Bridge_yaw_Control.Control_OutPut;
       SI.motorPWMR=Total_Controler.Pitch_Gyro_Control.Control_OutPut+Total_Controler.Bridge_yaw_Control.Control_OutPut;
    }
    else
    {
       SI.motorPWML=Total_Controler.Pitch_Gyro_Control.Control_OutPut-Total_Controler.Turn_Gyro_Control.Control_OutPut;
       SI.motorPWMR=Total_Controler.Pitch_Gyro_Control.Control_OutPut+Total_Controler.Turn_Gyro_Control.Control_OutPut;
    }
//    SI.motorPWML=constrain_float(SI.motorPWML,-8000,+8000);
//    SI.motorPWMR=constrain_float(SI.motorPWMR,-8000,+8000);
    if(SI.motorPWML>9999)SI.motorPWML=9999;
    if(SI.motorPWML<-9999)SI.motorPWML=-9999;
    if(SI.motorPWMR>9999)SI.motorPWMR=9999;
    if(SI.motorPWMR<-9999)SI.motorPWMR=-9999;
}






//-------------------------------------------------------------------------------------------------------------------
// pickUP
//  @param
// pickUP
//  @since
//-------------------------------------------------------------------------------------------------------------------

uint8 Pick_up()
{
    static int flag,c0,c1,c2;
    if(flag==0)
    {
        if(abs(SI.nowSpeed)<30)
        c0++;
        else
        c0=0;
        if(c0>10)
        flag=1,c0=0;
    }
    if(flag==1)
    {
      if(++c1>200)c1=0,flag=0;
      if(IMU.data.az>26000&&(IMU.angle.roll_a>(-70+M_ZERO)&&IMU.angle.roll_a)<(70+M_ZERO))
          flag=2;
    }
    if(flag==2)
    {
        if(++c2>100) c2=0;flag=0;
        if(SI.nowSpeed>135)
        {
            flag=0;
            return 1;
        }
    }

    if(IMU.angle.roll_a>35||IMU.angle.roll_a<-35||IMU.angle.pitch_a>35||IMU.angle.pitch_a<-35)
    {
        return 1;
    }
//    for(uint8_t i = (YM/2)  -5; i < YM ;++i)
//        {
//            for(uint8_t j = 0; j < XM ; ++j)
//            {
//                if(!basemap[i][j])
//                {
//                    return 0;
//                }
//            }
//        }
        return 0;
}
