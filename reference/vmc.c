/*
 * vmc.c
 *
 * Created on: 2024年12月3日
 *      Author: Administrator
 */
#include"vmc.h"


/*************************************************
Function: SERVO_init()
Description: 初始化舵机
Input: null
Output: null
Return: null
Others: null
*************************************************/




float servo_motor_duty1 = 90.0;                                                  // 嵌
float servo_motor_duty2 = 90.0;                                                  // 嵌
float servo_motor_duty3 = 90.0;                                                  // 嵌
float servo_motor_duty4 = 90.0;                                                  // 嵌
float servo_motor_dir = 1;                                                      // 阶刺

IKparam IKParam;
int16_t alphaLeftToAngle,betaLeftToAngle,alphaRightToAngle,betaRightToAngle;

void SERVO_init()
{
    pwm_init(SERVO_MOTOR_PWM1, SERVO_MOTOR_FREQ, 0);
    pwm_init(SERVO_MOTOR_PWM2, SERVO_MOTOR_FREQ, 0);
    pwm_init(SERVO_MOTOR_PWM3, SERVO_MOTOR_FREQ, 0);
    pwm_init(SERVO_MOTOR_PWM4, SERVO_MOTOR_FREQ, 0);
//    IKParam.YLeft = base_Y;
//    IKParam.YRight = base_Y;
//    IKParam.XLeft = Leg_ZERO;
//    IKParam.XRight = Leg_ZERO;
    IKParam.YLeft = base_Y;
    IKParam.YRight = base_Y;
    IKParam.XLeft = Leg_ZERO;
    IKParam.XRight = Leg_ZERO;
}

uint32 lim_duty(uint32 x)
{
    if(x>9999)return 9999;
    else if(x<1) return 1;
    else return x;
 }

void inverseKinematics(){
  float alpha1,alpha2,beta1,beta2;
  uint16_t servoLeftFront,servoLeftRear,servoRightFront,servoRightRear;

  float aLeft = 2 * IKParam.XLeft * L1;
  float bLeft = 2 * IKParam.YLeft * L1;
  float cLeft = IKParam.XLeft * IKParam.XLeft + IKParam.YLeft * IKParam.YLeft + L1 * L1 - L2 * L2;
  float dLeft = 2 * L4 * (IKParam.XLeft - L5);
  float eLeft = 2 * L4 * IKParam.YLeft;
  float fLeft = ((IKParam.XLeft - L5) * (IKParam.XLeft - L5) + L4 * L4 + IKParam.YLeft * IKParam.YLeft - L3 * L3);

  alpha1 = 2 * atan((bLeft + sqrt((aLeft * aLeft) + (bLeft * bLeft) - (cLeft * cLeft))) / (aLeft + cLeft));
  alpha2 = 2 * atan((bLeft - sqrt((aLeft * aLeft) + (bLeft * bLeft) - (cLeft * cLeft))) / (aLeft + cLeft));
  beta1 = 2 * atan((eLeft + sqrt((dLeft * dLeft) + eLeft * eLeft - (fLeft * fLeft))) / (dLeft + fLeft));
  beta2 = 2 * atan((eLeft - sqrt((dLeft * dLeft) + eLeft * eLeft - (fLeft * fLeft))) / (dLeft + fLeft));

  alpha1 = (alpha1 >= 0)?alpha1:(alpha1 + 2 * PI);
  alpha2 = (alpha2 >= 0)?alpha2:(alpha2 + 2 * PI);

  if(alpha1 >= PI/4) IKParam.alphaLeft = alpha1;
  else IKParam.alphaLeft = alpha2;
  if(beta1 >= 0 && beta1 <= PI/4) IKParam.betaLeft = beta1;
  else IKParam.betaLeft = beta2;

  float aRight = 2 * IKParam.XRight * L1;
  float bRight = 2 * IKParam.YRight * L1;
  float cRight = IKParam.XRight * IKParam.XRight + IKParam.YRight * IKParam.YRight + L1 * L1 - L2 * L2;
  float dRight = 2 * L4 * (IKParam.XRight - L5);
  float eRight = 2 * L4 * IKParam.YRight;
  float fRight = ((IKParam.XRight - L5) * (IKParam.XRight - L5) + L4 * L4 + IKParam.YRight * IKParam.YRight - L3 * L3);

  IKParam.alphaRight = 2 * atan((bRight + sqrt((aRight * aRight) + (bRight * bRight) - (cRight * cRight))) / (aRight + cRight));
  IKParam.betaRight = 2 * atan((eRight - sqrt((dRight * dRight) + eRight * eRight - (fRight * fRight))) / (dRight + fRight));

  alpha1 = 2 * atan((bRight + sqrt((aRight * aRight) + (bRight * bRight) - (cRight * cRight))) / (aRight + cRight));
  alpha2 = 2 * atan((bRight - sqrt((aRight * aRight) + (bRight * bRight) - (cRight * cRight))) / (aRight + cRight));
  beta1 = 2 * atan((eRight + sqrt((dRight * dRight) + eRight * eRight - (fRight * fRight))) / (dRight + fRight));
  beta2 = 2 * atan((eRight - sqrt((dRight * dRight) + eRight * eRight - (fRight * fRight))) / (dRight + fRight));

  alpha1 = (alpha1 >= 0)?alpha1:(alpha1 + 2 * PI);
  alpha2 = (alpha2 >= 0)?alpha2:(alpha2 + 2 * PI);

  if(alpha1 >= PI/4) IKParam.alphaRight = alpha1;
  else IKParam.alphaRight = alpha2;
  if(beta1 >= 0 && beta1 <= PI/4) IKParam.betaRight = beta1;
  else IKParam.betaRight = beta2;

  alphaLeftToAngle = (int)((IKParam.alphaLeft / 6.28) * 360);// alpha左TO角度
  betaLeftToAngle = (int)((IKParam.betaLeft / 6.28) * 360);

  alphaRightToAngle = (int)((IKParam.alphaRight / 6.28) * 360);
  betaRightToAngle = (int)((IKParam.betaRight / 6.28) * 360);

  servoLeftFront = 90 + betaLeftToAngle;
  servoLeftRear =  alphaLeftToAngle-90;
  servoRightFront = 90 - betaRightToAngle;
  servoRightRear = 270 - alphaRightToAngle;

    pwm_set_duty(SERVO_MOTOR_PWM1, lim_duty((uint32)SERVO_MOTOR_DUTY(servoRightRear+7)));
    pwm_set_duty(SERVO_MOTOR_PWM2, lim_duty((uint32)SERVO_MOTOR_DUTY(servoRightFront-3)));
    pwm_set_duty(SERVO_MOTOR_PWM3, lim_duty((uint32)SERVO_MOTOR_DUTY(servoLeftRear)));
    pwm_set_duty(SERVO_MOTOR_PWM4, lim_duty((uint32)SERVO_MOTOR_DUTY(servoLeftFront-7)));

}









