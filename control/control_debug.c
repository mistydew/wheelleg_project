#include "control_debug.h"

#include "control_config.h"
#include "control_core.h"
#include "imu_adapter.h"
#include "zf_common_debug.h"

#include <stdio.h>
#include <string.h>

static void control_debug_send_line(const char *line)
{
    debug_send_buffer((const uint8 *)line, (uint32)strlen(line));
}

void control_debug_output(const IMU_Data_t *imu,
                          int16 left_speed,
                          int16 right_speed,
                          uint32 tick_2ms_count)
{
    char buffer[512];
    const Control_Core_State_t *control = control_core_get_state();

    snprintf(buffer,
             sizeof(buffer),
             "t=%lu target_pitch=%.2f pitch=%.2f pitch_error=%.2f pitch_gyro=%.2f speed_avg_filt=%.1f speed_error=%.1f speed_integral=%.1f speed_p=%.1f speed_i=%.1f speed_out=%.1f balance_out=%.1f motor_cmd_sum=%.1f fault=%u\r\n",
             (unsigned long)tick_2ms_count,
             control->target_pitch,
             control->pitch,
             control->pitch_error,
             control->pitch_gyro,
             control->speed_average_filt,
             control->speed_error,
             control->speed_integral,
             control->speed_p,
             control->speed_i,
             control->speed_out,
             control->balance_out,
             control->motor_cmd_sum,
             (unsigned int)control->control_fault);
    (void)imu;
    (void)left_speed;
    (void)right_speed;
    control_debug_send_line(buffer);
}
