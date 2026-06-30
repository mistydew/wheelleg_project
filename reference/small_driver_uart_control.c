#include "small_driver_uart_control.h"

small_device_value_struct motor_value;      // 小驱动板通信数据结构


//-------------------------------------------------------------------------------------------------------------------
// 执行串口控制callback
// 参数：void
// 执行串口控制callback
// 使示 uart_control_callback(1000, -1000);
// 注意事项
//-------------------------------------------------------------------------------------------------------------------
void uart_control_callback(void)
{
    uint8 receive_data;                                                                     // 接收的单字节数据

    if(uart_query_byte(SMALL_DRIVER_UART, &receive_data))                                   // smalldriver串口
    {
        if(receive_data == 0xA5 && motor_value.receive_data_buffer[0] != 0xA5)              // 接收帧头
        {
            motor_value.receive_data_count = 0;                                             // 接收数据计数
        }

        motor_value.receive_data_buffer[motor_value.receive_data_count ++] = receive_data;  // 接收数据

        if(motor_value.receive_data_count >= 7)                                             // 小驱动板串口控制说明
        {
            if(motor_value.receive_data_buffer[0] == 0xA5)                                  // 接收帧头
            {

                motor_value.sum_check_data = 0;                                             // 和校验数据

                for(int i = 0; i < 6; i ++)
                {
                    motor_value.sum_check_data += motor_value.receive_data_buffer[i];       // 接收数据缓冲区
                }

                if(motor_value.sum_check_data == motor_value.receive_data_buffer[6])        // 和校验数据
                {

                    if(motor_value.receive_data_buffer[1] == 0x02)                          // 接收命令字
                    {
                        motor_value.receive_left_speed_data  = (((int)motor_value.receive_data_buffer[2] << 8) | (int)motor_value.receive_data_buffer[3]);  // 左轮速度数据

                        motor_value.receive_right_speed_data = (((int)motor_value.receive_data_buffer[4] << 8) | (int)motor_value.receive_data_buffer[5]);  // 右轮速度数据
                    }

                    motor_value.receive_data_count = 0;                                     // 接收数据计数

                    memset(motor_value.receive_data_buffer, 0, 7);                          // 接收数据缓冲区
                }
                else
                {
                    motor_value.receive_data_count = 0;                                     // 接收数据计数

                    memset(motor_value.receive_data_buffer, 0, 7);                          // 接收数据缓冲区
                }
            }
            else
            {
                motor_value.receive_data_count = 0;                                         // 接收数据计数

                memset(motor_value.receive_data_buffer, 0, 7);                              // 接收数据缓冲区
            }
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 设置smalldriverSET占空比
// 参数说明
// 参数说明
// 设置smalldriverSET占空比
// 使示 small_driver_set_duty(1000, -1000);
// 注意事项
//-------------------------------------------------------------------------------------------------------------------
void small_driver_set_duty(int16 left_duty, int16 right_duty)
{
    motor_value.send_data_buffer[0] = 0xA5;                                         // 帧头

    motor_value.send_data_buffer[1] = 0X01;                                         // 发送命令字

    motor_value.send_data_buffer[2] = (uint8)((left_duty & 0xFF00) >> 8);           // 左电机占空比高字节

    motor_value.send_data_buffer[3] = (uint8)(left_duty & 0x00FF);                  // 左电机占空比低字节

    motor_value.send_data_buffer[4] = (uint8)((right_duty & 0xFF00) >> 8);          // 右电机占空比高字节

    motor_value.send_data_buffer[5] = (uint8)(right_duty & 0x00FF);                 // 右电机占空比低字节

    motor_value.send_data_buffer[6] = 0;                                            // 校验和

    for(int i = 0; i < 6; i ++)
    {
        motor_value.send_data_buffer[6] += motor_value.send_data_buffer[i];         // 校验和
    }

    uart_write_buffer(SMALL_DRIVER_UART, motor_value.send_data_buffer, 7);                     // 发送数据缓冲区
}

//-------------------------------------------------------------------------------------------------------------------
// 获取smalldriverGET速度
// 参数：void
// 获取smalldriverGET速度
// 使示 small_driver_get_speed();
// 注意事项
//-------------------------------------------------------------------------------------------------------------------
void small_driver_get_speed(void)
{
    motor_value.send_data_buffer[0] = 0xA5;                                         // 帧头

    motor_value.send_data_buffer[1] = 0X02;                                         // 发送命令字

    motor_value.send_data_buffer[2] = 0x00;                                         // 保留字节

    motor_value.send_data_buffer[3] = 0x00;                                         // 保留字节

    motor_value.send_data_buffer[4] = 0x00;                                         // 保留字节

    motor_value.send_data_buffer[5] = 0x00;                                         // 保留字节

    motor_value.send_data_buffer[6] = 0xA7;                                         // 校验和

    uart_write_buffer(SMALL_DRIVER_UART, motor_value.send_data_buffer, 7);                     // 发送数据缓冲区
}


//-------------------------------------------------------------------------------------------------------------------
// 初始化smalldriverinit
// 参数：void
// 初始化smalldriver
// 使示 small_driver_init();
// 注意事项
//-------------------------------------------------------------------------------------------------------------------
void small_driver_init(void)
{
    memset(motor_value.send_data_buffer, 0, 7);                             // 发送数据缓冲区

    memset(motor_value.receive_data_buffer, 0, 7);                          // 接收数据缓冲区

    motor_value.receive_data_count          = 0;

    motor_value.sum_check_data              = 0;

    motor_value.receive_right_speed_data    = 0;

    motor_value.receive_left_speed_data     = 0;
}


//-------------------------------------------------------------------------------------------------------------------
// 初始化smalldriver串口init
// 参数：void
// 初始化smalldriver串口
// 使示 small_driver_uart_init();
// 注意事项
//-------------------------------------------------------------------------------------------------------------------
void small_driver_uart_init(void)
{
    uart_init(SMALL_DRIVER_UART, SMALL_DRIVER_BAUDRATE, SMALL_DRIVER_RX, SMALL_DRIVER_TX);      // smalldriverRX

    uart_rx_interrupt(SMALL_DRIVER_UART, 1);                                                    // 使用示例

    small_driver_init();                                                                        // 小驱动板串口控制说明

    small_driver_set_duty(0, 0);                                                                // 小驱动板串口控制说明

    small_driver_get_speed();                                                                   // smalldriverGET速度
}

void Motro_Shifting()
{
    if(runState==RUNNING)
    small_driver_set_duty(-SI.motorPWML, -SI.motorPWMR);   // 电机pwml

}


void stopMotor()
{
    small_driver_set_duty(0,0);
}





