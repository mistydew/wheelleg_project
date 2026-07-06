#include "control_tick.h"

#include "control_config.h"
#include "control_core.h"
#include "control_debug.h"
#include "control_menu.h"
#include "control_motor_sign_test.h"
#include "imu_adapter.h"
#include "leg_control.h"
#include "motor_adapter.h"
#include "zf_driver_pit.h"

#define CONTROL_TICK_PIT        (PIT_CH0)
#define CONTROL_TICK_PERIOD_MS  (2u)

volatile uint8 control_2ms_flag = 0;
volatile uint32 control_2ms_tick_count = 0;
volatile uint32 control_10ms_tick_count = 0;
volatile uint32 control_debug_print_count = 0;

static uint8 control_10ms_divider = 0;
static uint8 control_debug_print_divider = 0;
static uint8 control_leg_divider = 0;
static uint8 control_imu_init_result = 0;
static int16 control_left_speed = 0;
static int16 control_right_speed = 0;
static uint8 control_speed_measurement_valid = 0;

static void control_tick_update_leg(const IMU_Data_t *imu)
{
#if LEG_ENABLE_TARGET_UPDATE
    LegControlState_t leg_state;
    const Control_Core_State_t *control = control_core_get_state();
    const Control_Balance_Mode_t *mode = control_core_get_balance_mode();
    const Control_Menu_t *menu = control_menu_get_const();
    uint8 leg_balance_enable = menu->features.leg_balance_enable ? 1u : 0u;

    if(0 == imu)
    {
        return;
    }

    if(!imu_cal_done)
    {
        control_leg_divider = 0;
        return;
    }

    control_leg_divider++;
    if(control_leg_divider < LEG_UPDATE_PERIOD_TICKS)
    {
        return;
    }
    control_leg_divider = 0;

    leg_state.bridge = mode->bridge;
    leg_state.ramp = mode->ramp;
    leg_state.hengduanroad = mode->hengduanroad;
    leg_state.n1 = mode->n1;
    leg_state.jump_flag = mode->jump_flag;
    leg_state.balance_enable = leg_balance_enable;
    leg_state.speedControlOutput = leg_balance_enable ? control->speed_out : 0.0f;
    leg_state.rollCompensateOutput = 0.0f;
    leg_state.rollAngle = imu->angle.roll_a;
    leg_state.rollGyroX = imu->data.gx_a;
    leg_state.bridgeBaseY = mode->bridge_base_y;
    leg_state.rampY = mode->ramp_y;
    leg_state.jumpRaiseEndTicks = mode->jump_raise_end_ticks;

    Leg_UpdateTarget(&leg_state);
    (void)Leg_ApplyIK();
#else
    (void)imu;
#endif
}

static void control_tick_apply_motor_output(void)
{
#if CONTROL_ENABLE_MOTOR_SIGN_TEST
    control_motor_sign_test_apply();
#elif CONTROL_ENABLE_TARGET_PITCH_MEASURE
    motor_stop();
#elif CONTROL_ENABLE_MOTOR_OUTPUT
    if(control_core_get_state()->control_ready &&
       control_core_get_state()->armed &&
       !control_core_get_state()->control_fault)
    {
        motor_set_output((int16_t)control_core_get_state()->motor_left_calc,
                         (int16_t)control_core_get_state()->motor_right_calc);
    }
    else
    {
        motor_stop();
    }
#else
    motor_stop();
#endif
}

void control_tick_init(void)
{
    control_2ms_flag = 0;
    control_2ms_tick_count = 0;
    control_10ms_tick_count = 0;
    control_debug_print_count = 0;
    control_10ms_divider = 0;
    control_debug_print_divider = 0;
    control_leg_divider = 0;
    control_speed_measurement_valid = 0;

    control_imu_init_result = imu_adapter_init();
    (void)control_imu_init_result;

    motor_adapter_init();
    motor_stop();
    control_core_init();
    control_motor_sign_test_init();
    Leg_Init();

    pit_ms_init(CONTROL_TICK_PIT, CONTROL_TICK_PERIOD_MS);
}

void control_tick_2ms_isr_hook(void)
{
    control_2ms_flag = 1;
}

void control_2ms_task(void)
{
    control_2ms_tick_count++;
    imu_adapter_update();

    control_speed_measurement_valid = motor_consume_speed_update_flag();
    if(control_speed_measurement_valid)
    {
        control_left_speed = (int16)motor_get_left_speed();
        control_right_speed = (int16)motor_get_right_speed();
    }

    control_10ms_divider++;
    if(control_10ms_divider >= CONTROL_SPEED_REQ_PERIOD_TICKS)
    {
        control_10ms_divider = 0;
        control_10ms_tick_count++;
        motor_request_speed();
    }

    control_core_2ms_task(imu_adapter_get_data(),
                          control_left_speed,
                          control_right_speed,
                          control_speed_measurement_valid);
    control_tick_update_leg(imu_adapter_get_data());
    control_motor_sign_test_2ms_task(imu_cal_done, control_core_get_state()->control_fault);
    control_tick_apply_motor_output();

    control_debug_print_divider++;
    if(control_debug_print_divider >= CONTROL_DEBUG_PRINT_DIV)
    {
        control_debug_print_divider = 0;
        control_debug_print_count++;
        control_debug_output(imu_adapter_get_data(),
                             control_left_speed,
                             control_right_speed,
                             control_2ms_tick_count);
    }
}
