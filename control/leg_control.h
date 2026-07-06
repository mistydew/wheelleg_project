#ifndef LEG_CONTROL_H
#define LEG_CONTROL_H

#include "zf_common_typedef.h"

typedef struct
{
    float alphaLeft;
    float betaLeft;
    float alphaRight;
    float betaRight;
    float XLeft;
    float YLeft;
    float XRight;
    float YRight;
} LegIKParam_t;

typedef struct
{
    uint8 bridge;
    uint8 ramp;
    uint8 hengduanroad;
    uint8 n1;
    uint8 jump_flag;
    uint8 balance_enable;
    float speedControlOutput;
    float rollCompensateOutput;
    float rollAngle;
    float rollGyroX;
    float bridgeBaseY;
    float rampY;
    uint16 jumpRaiseEndTicks;
} LegControlState_t;

typedef struct
{
    float servoLeftFront;
    float servoLeftRear;
    float servoRightFront;
    float servoRightRear;
    uint8 ik_valid;
    uint8 servo_output_enabled;
    uint8 balance_enabled;
    uint32 update_count;
    uint32 ik_count;
    uint32 ik_invalid_count;
    uint16 leg_time;
    uint16 leg_time2;
    uint16 jump_time;
    uint8 bridge_latched;
    uint8 bridge_recovering;
    uint8 jump_active;
    float roll_error;
    float roll_integral;
    float roll_p;
    float roll_i;
    float roll_d;
    float roll_out;
} LegRuntime_t;

extern LegIKParam_t IKParam;

void Leg_Init(void);
void Leg_UpdateTarget(const LegControlState_t *state);
uint8 Leg_ApplyIK(void);
const LegIKParam_t *Leg_GetIKParam(void);
const LegRuntime_t *Leg_GetRuntime(void);

#endif
