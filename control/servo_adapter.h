#ifndef SERVO_ADAPTER_H
#define SERVO_ADAPTER_H

#include <stdint.h>

#define SERVO_PWM_FREQ_HZ       (50u)
#define SERVO_MIN_US            (500u)
#define SERVO_MID_US            (1500u)
#define SERVO_MAX_US            (2500u)
#define SERVO_COUNT             (4u)

void servo_adapter_init(void);
void servo_set_angle(uint8_t id, float angle_deg);
void servo_set_pulse_us(uint8_t id, uint16_t pulse_us);

#endif
