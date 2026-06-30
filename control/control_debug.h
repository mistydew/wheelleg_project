#ifndef CONTROL_DEBUG_H
#define CONTROL_DEBUG_H

#include "control_types.h"

void control_debug_output(const IMU_Data_t *imu,
                          int16 left_speed,
                          int16 right_speed,
                          uint32 tick_2ms_count);

#endif
