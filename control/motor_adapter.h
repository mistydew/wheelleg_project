#ifndef MOTOR_ADAPTER_H
#define MOTOR_ADAPTER_H

#include <stdint.h>

#define MOTOR_OUTPUT_MAX    (10000)

void motor_adapter_init(void);
void motor_request_speed(void);
void motor_set_output(int16_t left, int16_t right);
void motor_stop(void);
uint8_t motor_consume_speed_update_flag(void);
int16_t motor_get_left_speed(void);
int16_t motor_get_right_speed(void);
int16_t motor_get_left_speed_raw(void);
int16_t motor_get_right_speed_raw(void);

#endif
