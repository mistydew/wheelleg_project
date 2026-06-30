/*
 * SAMURAI.c
 *
 * Created on: 2020年12月17日
 *      Author: Administrator
 */

#include "SAMURAI.h"
extern uint32 runTimeTemp;


volatile RunState runState = STOP;
volatile StopReason stopReason;
volatile RunMode runMode = NORMAL_RUN;
volatile RunSpeedMode runSpeedMode = CONSTANT_SPEED;
CAMERA_DEBUG_VAR cameraDebugVAR;
RoadRecord road_data[RoadRecord_SIZE];
ProgramRunTime programRunTime;
uint32 runTimeTemp=0;
CoreStatus cpu0 = WORKING;
CoreStatus cpu1 = WAITING;
uint8 call_bmx055_flag = 0;
uint16 sdSaveCnt=0;                // SD拇
uint16 over3msTimeCnt=0;
uint16 over5msTimeCnt=0;
uint16 over8msTimeCnt=0;

uint16 programCnt=0;               // programCNT
uint16 programOver18Cnt=0;         // programover18CNT
float sdStability=0;                 // SDstability
float programStability=0;            // programstability
uint16 maxAllTime=0;               // 最大值ALLtime
uint8 img_prepared = 0;
uint32 tickCnt;
void init_all()
{
        /* 串级控制说明 */
       //gpio_init(BEEP_ENABLE, GPO, 0, GPO_PUSH_PULL);//1
       gpio_init(P11_9, GPO,0, GPO_PUSH_PULL);//1
       Total_PID_Init();
       tft180_set_dir (TFT180_CROSSWISE_180);
       tft180_init();
       Total_PID_Init();
     //  tft180_show_string(0,0,"LCD_INIT");
       switch_init();//1
      speed_init();
      // tft180_show_string(0,16,"MOTOR_INIT");
     //  tft180_show_string(0,32,"SWITCH_INIT");
       time_init();
      // tft180_show_string(0,48,"TIME_INIT");
       Key_init(KEY_MAX);//1
      // tft180_show_string(0,64,"KEY_INIT");
              /*************************************************
       Function: time_init()
       Description: 初始化timeinit
       Input: null
       Output: null
       Return: null
       Others: null
       *************************************************/
       //IMU_Offset_Init(5.0);
       Attitude_Init();
       tft180_show_string(0,60,"IMU_INIT");

       uart_init(UART_2,115200,UART2_TX_P33_9,UART2_RX_P33_8);
       uart_rx_interrupt(UART_2, 1);
       small_driver_uart_init();
       if(GET_SWITCH4())
       {
       while(!sd_init())o2_optimize = 1;
           tft180_show_string(0,80,"SD CARD INITED");
       }
       else
       {
           tft180_show_string(0,96,"NO SD CARD");
       }
       deviationParam_init();
       /* 初始化time */
       //SERVO_init();//1
     //  tft180_show_string(0,112,"SERVO_INIT");
       RecoderQueue_init(&roadRecorderQueue,road_data);
       mt9v03x_init();//1//
       tft180_show_string(0,0,"CAMERA_INIT");
       NVIC_init();
       //interrupt_global_enable(0);
       standard();
       cameraDebugVarInit();
       MainMenu_Set();
       cameraVarInitFromEeprom();
       mt9v03x_init();
       dl1b_init();
}

void time_init()
{
    PRT.maxWhileTime = 0;
    PRT.aveWhileTime = 0;
    PRT.whileTime = 0;
    PRT._whileTime = 0;
    PRT.maxGoTime = 0;
    PRT.aveGoTime = 0;
    PRT.goTime = 0;
    PRT.allTime=0;
    PRT.sdSaveTime=0;
    PRT.vcanTime=0;
}

void waitFinishGetImg()
{
    while(!mt9v03x_finish_flag)
    {
        o2_optimize = 1;
    }
}

void startGetImg()
{
    mt9v03x_finish_flag = 0;
}
void NVIC_init()
{
   pit_ms_init(CCU60_CH0, 2);
   //pit_ms_init(CCU60_CH1, 5);
    //pit_ms_init(CCU61_CH0, 10);
    //enableInterrupts();
}

void dealTime()
{
    if (PRT.whileTime > PRT.maxWhileTime)
    {
        PRT.maxWhileTime = PRT.whileTime;
    }
    if (PRT.goTime > PRT.maxGoTime)
    {
        PRT.maxGoTime = PRT.goTime;
    }
}


void cameraDebugVarInit()
{
    cameraDebugVAR.AUTO_EXP_TEMP=0;
    cameraDebugVAR.EXP_TIME_TEMP=450;
    cameraDebugVAR.FPS_TEMP=100;
    cameraDebugVAR.GAIN_TEMP=32;
}


void cameraVarInitFromEeprom()
{
    // MYmemcpy
    // MYmemcpy
    mt9v03x_set_confing_buffer[1][1]=(int16)cameraDebugVAR.AUTO_EXP_TEMP;

    // MYmemcpy
    mt9v03x_set_confing_buffer[2][1]=(int16)cameraDebugVAR.EXP_TIME_TEMP;

    // MYmemcpy
    mt9v03x_set_confing_buffer[3][1]=(int16)cameraDebugVAR.FPS_TEMP;

    // MYmemcpy
    mt9v03x_set_confing_buffer[8][1]=(int16)cameraDebugVAR.GAIN_TEMP;

}

void myMemcpy(uint8 *distBuff,uint8 *regionBuff,uint32 size)
{
    for(uint32 i=0;i<size;i++)
    {
        distBuff[i]=regionBuff[i];
    }
}


void mySystickDelay_us(uint32 time_us)
{
    tickCnt = 0;
    uint8 a;
    while(tickCnt<time_us)
    {
        a+=1; // A
    }
}
