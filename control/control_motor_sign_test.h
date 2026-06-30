#ifndef CONTROL_MOTOR_SIGN_TEST_H
#define CONTROL_MOTOR_SIGN_TEST_H

#include "zf_common_typedef.h"

typedef struct
{
    uint8 phase;
    uint8 done;
    uint8 output_enable;
    uint32 phase_tick;
    int16 cmd_left;
    int16 cmd_right;
} Control_Motor_Sign_Test_State_t;

extern Control_Motor_Sign_Test_State_t control_motor_sign_test_state;

void control_motor_sign_test_init(void);
void control_motor_sign_test_2ms_task(uint8 imu_ready, uint8 fault);
void control_motor_sign_test_apply(void);
const Control_Motor_Sign_Test_State_t *control_motor_sign_test_get_state(void);

#endif
