/*
 * vmc.h
 *
 * Created on: 2024年12月3日
 *      Author: Administrator
 */

#ifndef CODE_VMC_H_
#define CODE_VMC_H_
#include "zf_common_headfile.h"

// 虚拟模型控制说明
//#define SERVO_MOTOR_PWM2             (ATOM3_CH0_P33_10)
//#define SERVO_MOTOR_PWM3             (ATOM1_CH2_P33_11)
//#define SERVO_MOTOR_PWM4             (ATOM3_CH4_P33_12)

#define SERVO_MOTOR_PWM1             (ATOM1_CH2_P33_11)
#define SERVO_MOTOR_PWM2             (ATOM3_CH4_P33_12)
#define SERVO_MOTOR_PWM3             (ATOM3_CH0_P33_10)
#define SERVO_MOTOR_PWM4             (ATOM3_CH5_P33_13)

#define SERVO_MOTOR_FREQ            (300)                                       // 舵机电机频率

#define SERVO_MOTOR_L_MAX           (50 )                                       // 舵机电机L最大值
#define SERVO_MOTOR_R_MAX           (150)                                       // 舵机电机R最大值

#define SERVO_MOTOR_DUTY(x)         ((float)PWM_DUTY_MAX/(1000.0/(float)SERVO_MOTOR_FREQ)*(0.5+(float)(x)/90.0))

#define L1  60
#define L2  100
#define L3  100
#define L4  60
#define L5  37


typedef struct{
    float alphaLeft, betaLeft;
    float alphaRight, betaRight;
    float XLeft,YLeft;
    float XRight, YRight;
}IKparam;

void  SERVO_init();
void inverseKinematics();


extern IKparam IKParam;


#endif /* CODE_VMC_H_ */
