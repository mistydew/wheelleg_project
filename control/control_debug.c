#include "control_debug.h"

#include "control_config.h"
#include "control_core.h"
#include "imu_adapter.h"
#include "leg_control.h"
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
    char buffer[1536];
    const Control_Core_State_t *control = control_core_get_state();
    const LegRuntime_t *leg = Leg_GetRuntime();

    snprintf(buffer,
             sizeof(buffer),
             "t=%lu cal=%u cal_n=%lu cal_static=%u cal_rej=%lu ready=%u armed=%u fault=%u bridge=%u ramp=%u jump=%u hroad=%u soft=%.1f target_pitch=%.2f pitch=%.2f pitch_error=%.2f pitch_gyro=%.2f balance_p=%.1f balance_i=%.1f balance_d=%.1f balance_out=%.1f speed_l=%d speed_r=%d speed_valid=%u target_speed=%.1f speed_avg_filt=%.1f speed_error=%.1f speed_p=%.1f speed_i=%.1f speed_d=%.1f speed_out=%.1f target_turn=%.1f target_yaw=%.1f yaw=%.1f yaw_out=%.1f turn_out=%.1f leg_x=%.1f leg_y_l=%.1f leg_y_r=%.1f servo_lf=%.1f servo_lr=%.1f servo_rf=%.1f servo_rr=%.1f leg_roll_out=%.1f ik=%u motor_sum=%.1f motor_l=%.1f motor_r=%.1f\r\n",
             (unsigned long)tick_2ms_count,
             (unsigned int)imu_cal_done,
             (unsigned long)imu_cal_sample_count,
             (unsigned int)imu_cal_static_ok,
             (unsigned long)imu_cal_reject_count,
             (unsigned int)control->control_ready,
             (unsigned int)control->armed,
             (unsigned int)control->control_fault,
             (unsigned int)control->bridge,
             (unsigned int)control->ramp,
             (unsigned int)control->jump_flag,
             (unsigned int)control->hengduanroad,
             control->soft_limit,
             control->target_pitch,
             control->pitch,
             control->pitch_error,
             control->pitch_gyro,
             control->balance_p,
             control->balance_i,
             control->balance_d,
             control->balance_out,
             (int)left_speed,
             (int)right_speed,
             (unsigned int)control->speed_measurement_valid,
             control->target_speed,
             control->speed_average_filt,
             control->speed_error,
             control->speed_p,
             control->speed_i,
             control->speed_d,
             control->speed_out,
             control->target_turn,
             control->target_yaw,
             control->yaw,
             control->yaw_out,
             control->turn_out,
             IKParam.XLeft,
             IKParam.YLeft,
             IKParam.YRight,
             leg->servoLeftFront - 7.0f,
             leg->servoLeftRear,
             leg->servoRightFront - 3.0f,
             leg->servoRightRear + 7.0f,
             leg->roll_out,
             (unsigned int)leg->ik_valid,
             control->motor_cmd_sum,
             control->motor_left_calc,
             control->motor_right_calc);
    (void)imu;
    control_debug_send_line(buffer);
}
