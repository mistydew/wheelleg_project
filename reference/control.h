/*
 * control.h
 *
 * Created on: 2023年12月2日
 *      Author: Administrator
 */

#ifndef CODE_CONTROL_H_
#define CODE_CONTROL_H_
#include "zf_common_headfile.h"

extern uint16 counterbalance;

// 姿态与运动控制说明
void Gyro_Control();
void Angle_Control();
// 姿态与运动控制说明
void Speed_control();
// 姿态与运动控制说明
void Altitude_Control(void);
// 姿态与运动控制说明
void Total_Control();
// 姿态与运动控制说明
void Control_Output();
float Get_Tar_Gyro();
uint8 Pick_up();

extern float M_ZERO;
extern uint16 Speed_Feedforward_Rate;
extern uint16 Servo_P;
extern uint16 Roll_Feedforward_Kp,Roll_Feedforward_Kd;
extern float Last_Roll_Gyro_Control_Expect;
extern float Curvature;
extern uint16 ANGLE_KP;
extern volatile uint32 Time_100ms;
extern uint16 cal_speed_KP_1;
extern uint16 cal_speed_Kd_1;
extern uint16 cal_speed_KP_2;
extern uint16 cal_speed_Kd_2;
extern float Leg_ZERO;
extern uint16 limitation_1;
extern uint16 limitation_2;
extern uint16 limitation_A_1;
extern uint16 limitation_A_2;
extern uint16 limitation_R;
extern uint16 limitation_C;
extern uint16 cur_p;
extern float Rmap_Yaw;
extern float temp[2];
extern float MIN_Cur;
extern float bridge_yaw;
extern  uint16 leg_time2;
extern float b;
//extern float a;
extern float c;
extern volatile uint8 speed_Flag;
extern volatile uint8 angle_Flag;
extern uint16 leg_time;
extern float change_zero;
extern float jump_flag;
extern float base_Y;

extern Butter_Parameter LPF_X;
extern Butter_BufferData  LPF_Buffer_X;

void Total_Control();

#endif /* CODE_CONTROL_H_ */


