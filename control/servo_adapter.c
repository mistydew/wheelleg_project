#include "servo_adapter.h"

#include "zf_driver_pwm.h"

#define SERVO_PWM_CH_UNUSED     (TCPWM_CH_NUM)

static const pwm_channel_enum servo_pwm_channels[SERVO_COUNT] =
{
    LEG_SERVO_PWM1_CHANNEL,
    LEG_SERVO_PWM2_CHANNEL,
    LEG_SERVO_PWM3_CHANNEL,
    LEG_SERVO_PWM4_CHANNEL,
};

static uint16_t servo_limit_pulse(uint16_t pulse_us)
{
    if(pulse_us < SERVO_MIN_US)
    {
        return SERVO_MIN_US;
    }
    if(pulse_us > SERVO_MAX_US)
    {
        return SERVO_MAX_US;
    }
    return pulse_us;
}

static uint32 servo_pulse_to_duty(uint16_t pulse_us)
{
    return ((uint32)pulse_us * (uint32)SERVO_PWM_FREQ_HZ * PWM_DUTY_MAX) / 1000000u;
}

void servo_adapter_init(void)
{
    uint8_t i;

    for(i = 0; i < SERVO_COUNT; i++)
    {
        if(SERVO_PWM_CH_UNUSED != servo_pwm_channels[i])
        {
            pwm_init(servo_pwm_channels[i], SERVO_PWM_FREQ_HZ, servo_pulse_to_duty(SERVO_MID_US));
        }
    }
}

void servo_set_angle(uint8_t id, float angle_deg)
{
    uint16_t pulse_us;

    if(angle_deg < 0.0f)
    {
        angle_deg = 0.0f;
    }
    if(angle_deg > 180.0f)
    {
        angle_deg = 180.0f;
    }

    if(angle_deg <= 90.0f)
    {
        pulse_us = (uint16_t)(SERVO_MIN_US + ((SERVO_MID_US - SERVO_MIN_US) * angle_deg / 90.0f));
    }
    else
    {
        pulse_us = (uint16_t)(SERVO_MID_US + ((SERVO_MAX_US - SERVO_MID_US) * (angle_deg - 90.0f) / 90.0f));
    }

    servo_set_pulse_us(id, pulse_us);
}

void servo_set_pulse_us(uint8_t id, uint16_t pulse_us)
{
    if(id >= SERVO_COUNT)
    {
        return;
    }

    if(SERVO_PWM_CH_UNUSED == servo_pwm_channels[id])
    {
        return;
    }

    pwm_set_duty(servo_pwm_channels[id], servo_pulse_to_duty(servo_limit_pulse(pulse_us)));
}
