#include "control_motor_sign_test.h"

#include "control_config.h"
#include "motor_adapter.h"

Control_Motor_Sign_Test_State_t control_motor_sign_test_state;

static void control_motor_sign_test_set_command_for_phase(uint8 phase)
{
    const int16 duty = (int16)CONTROL_MOTOR_SIGN_TEST_DUTY;

    control_motor_sign_test_state.cmd_left = 0;
    control_motor_sign_test_state.cmd_right = 0;

    switch(phase)
    {
        case 1:
        {
            control_motor_sign_test_state.cmd_left = duty;
            control_motor_sign_test_state.cmd_right = duty;
            break;
        }
        case 3:
        {
            control_motor_sign_test_state.cmd_left = -duty;
            control_motor_sign_test_state.cmd_right = -duty;
            break;
        }
        case 5:
        {
            control_motor_sign_test_state.cmd_left = duty;
            control_motor_sign_test_state.cmd_right = 0;
            break;
        }
        case 7:
        {
            control_motor_sign_test_state.cmd_left = 0;
            control_motor_sign_test_state.cmd_right = duty;
            break;
        }
        default:
        {
            break;
        }
    }
}

static void control_motor_sign_test_force_stop(uint8 done)
{
    control_motor_sign_test_state.cmd_left = 0;
    control_motor_sign_test_state.cmd_right = 0;
    control_motor_sign_test_state.output_enable = 0;
    if(done)
    {
        control_motor_sign_test_state.phase = 8;
        control_motor_sign_test_state.done = 1;
    }
}

void control_motor_sign_test_init(void)
{
    control_motor_sign_test_state.phase = 0;
    control_motor_sign_test_state.done = 0;
    control_motor_sign_test_state.output_enable = 0;
    control_motor_sign_test_state.phase_tick = 0;
    control_motor_sign_test_state.cmd_left = 0;
    control_motor_sign_test_state.cmd_right = 0;
}

void control_motor_sign_test_2ms_task(uint8 imu_ready, uint8 fault)
{
#if CONTROL_ENABLE_MOTOR_SIGN_TEST
    if(fault)
    {
        control_motor_sign_test_force_stop(1);
        return;
    }

    if(!imu_ready)
    {
        control_motor_sign_test_force_stop(0);
        return;
    }

    if(control_motor_sign_test_state.done)
    {
        control_motor_sign_test_force_stop(1);
        return;
    }

    control_motor_sign_test_set_command_for_phase(control_motor_sign_test_state.phase);
    control_motor_sign_test_state.output_enable =
        (uint8)((0 != control_motor_sign_test_state.cmd_left) ||
                (0 != control_motor_sign_test_state.cmd_right));

    control_motor_sign_test_state.phase_tick++;
    if(control_motor_sign_test_state.phase_tick >= CONTROL_MOTOR_SIGN_TEST_PHASE_TICKS)
    {
        control_motor_sign_test_state.phase_tick = 0;
        if(control_motor_sign_test_state.phase < 8u)
        {
            control_motor_sign_test_state.phase++;
        }

        if(control_motor_sign_test_state.phase >= 8u)
        {
            control_motor_sign_test_force_stop(1);
        }
    }
#else
    (void)imu_ready;
    (void)fault;
    control_motor_sign_test_force_stop(1);
#endif
}

void control_motor_sign_test_apply(void)
{
#if CONTROL_ENABLE_MOTOR_SIGN_TEST
    if(control_motor_sign_test_state.output_enable && !control_motor_sign_test_state.done)
    {
        motor_set_output(control_motor_sign_test_state.cmd_left,
                         control_motor_sign_test_state.cmd_right);
    }
    else
    {
        motor_stop();
    }
#else
    motor_stop();
#endif
}

const Control_Motor_Sign_Test_State_t *control_motor_sign_test_get_state(void)
{
    return &control_motor_sign_test_state;
}
