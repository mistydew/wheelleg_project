#include "motor_adapter.h"

#include "control_config.h"
#include "small_driver_uart_control.h"

#define MOTOR_SWAP_LR              (1)
#define MOTOR_INVERT_LEFT_CMD      (1)
#define MOTOR_INVERT_RIGHT_CMD     (0)
#define MOTOR_INVERT_LEFT_SPEED    (1)
#define MOTOR_INVERT_RIGHT_SPEED   (0)

static int16_t motor_apply_sign(int16_t value, uint8_t invert)
{
    int32_t signed_value = (int32_t)value;

    if(invert)
    {
        signed_value = -signed_value;
    }

    if(signed_value > INT16_MAX)
    {
        signed_value = INT16_MAX;
    }
    if(signed_value < INT16_MIN)
    {
        signed_value = INT16_MIN;
    }

    return (int16_t)signed_value;
}

static void motor_map_logical_to_physical(int16_t logical_left,
                                          int16_t logical_right,
                                          int16_t *physical_left,
                                          int16_t *physical_right)
{
    int16_t mapped_left = motor_apply_sign(logical_left, MOTOR_INVERT_LEFT_CMD);
    int16_t mapped_right = motor_apply_sign(logical_right, MOTOR_INVERT_RIGHT_CMD);

#if MOTOR_SWAP_LR
    *physical_left = mapped_right;
    *physical_right = mapped_left;
#else
    *physical_left = mapped_left;
    *physical_right = mapped_right;
#endif
}

int16_t motor_get_left_speed_raw(void)
{
    return (int16_t)small_driver_value.receive_left_speed_data;
}

int16_t motor_get_right_speed_raw(void)
{
    return (int16_t)small_driver_value.receive_right_speed_data;
}

static int16_t motor_limit_output(int16_t value)
{
    int16_t limit = MOTOR_OUTPUT_MAX;

    if(CONTROL_MOTOR_OUTPUT_LIMIT < limit)
    {
        limit = CONTROL_MOTOR_OUTPUT_LIMIT;
    }

    if(value > limit)
    {
        return limit;
    }
    if(value < -limit)
    {
        return (int16_t)-limit;
    }
    return value;
}

static int16_t motor_limit_enabled_output(int16_t value)
{
#if CONTROL_ENABLE_MOTOR_TEST || CONTROL_ENABLE_MOTOR_SIGN_TEST
    if(value > CONTROL_MOTOR_TEST_OUTPUT_MAX)
    {
        return CONTROL_MOTOR_TEST_OUTPUT_MAX;
    }
    if(value < -CONTROL_MOTOR_TEST_OUTPUT_MAX)
    {
        return -CONTROL_MOTOR_TEST_OUTPUT_MAX;
    }
    return value;
#elif CONTROL_ENABLE_MOTOR_OUTPUT
    return value;
#else
    (void)value;
    return 0;
#endif
}

void motor_adapter_init(void)
{
    small_driver_uart_init();
}

void motor_request_speed(void)
{
    small_driver_get_speed(&small_driver_value);
}

void motor_set_output(int16_t left, int16_t right)
{
    int16_t physical_left;
    int16_t physical_right;

    left = motor_limit_output(left);
    right = motor_limit_output(right);
    left = motor_limit_enabled_output(left);
    right = motor_limit_enabled_output(right);
    motor_map_logical_to_physical(left, right, &physical_left, &physical_right);
    small_driver_set_duty(&small_driver_value, (int16)physical_left, (int16)physical_right);
}

void motor_stop(void)
{
    small_driver_set_duty(&small_driver_value, 0, 0);
}

uint8_t motor_consume_speed_update_flag(void)
{
    uint8_t updated = (uint8_t)small_driver_value.speed_data_updated;

    small_driver_value.speed_data_updated = 0u;
    return updated;
}

int16_t motor_get_left_speed(void)
{
#if MOTOR_SWAP_LR
    return motor_apply_sign(motor_get_right_speed_raw(), MOTOR_INVERT_LEFT_SPEED);
#else
    return motor_apply_sign(motor_get_left_speed_raw(), MOTOR_INVERT_LEFT_SPEED);
#endif
}

int16_t motor_get_right_speed(void)
{
#if MOTOR_SWAP_LR
    return motor_apply_sign(motor_get_left_speed_raw(), MOTOR_INVERT_RIGHT_SPEED);
#else
    return motor_apply_sign(motor_get_right_speed_raw(), MOTOR_INVERT_RIGHT_SPEED);
#endif
}
