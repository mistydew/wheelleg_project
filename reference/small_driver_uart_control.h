#ifndef SMALL_DRIVER_UART_CONTROL_H_
#define SMALL_DRIVER_UART_CONTROL_H_

#include "zf_common_headfile.h"


#define SMALL_DRIVER_UART                       (UART_0        )

#define SMALL_DRIVER_BAUDRATE                   (460800        )

#define SMALL_DRIVER_RX                         (UART0_TX_P15_2)

#define SMALL_DRIVER_TX                         (UART0_RX_P15_3)

typedef struct
{
    uint8 send_data_buffer[7];                  // 发送数据缓冲区

    uint8 receive_data_buffer[7];               // 接收数据缓冲区

    uint8 receive_data_count;                   // 接收数据计数

    uint8 sum_check_data;                       // 校验和

    int16 receive_left_speed_data;              // 左轮速度数据

    int16 receive_right_speed_data;             // 右轮速度数据

}small_device_value_struct;

extern small_device_value_struct motor_value;



void uart_control_callback(void);                                   // 小驱动板串口控制说明

void small_driver_set_duty(int16 left_duty, int16 right_duty);      // 左占空比

void small_driver_get_speed(void);                                  // 小驱动板串口控制说明

void small_driver_uart_init(void);                                  // 小驱动板串口控制说明

void Motro_Shifting();
void stopMotor();
#endif



