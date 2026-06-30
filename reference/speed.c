/*
 * speed.c
 *
 * Created on: 2021年8月11日
 *      Author: 95159
 */

#include "speed.h"
#ifdef BOOM7_QT_DEBUG
#include "mainwindow.h"
extern int32 nowSpeedL_SD;
extern int32 nowSpeedR_SD;
extern MainWindow *m;
#endif

//from deal_img.c
extern IMG_FLAGS IF;
extern IMG_FLAGS LAST_IF;
extern IMG_INFO II;
extern uint8 judgedRampNum;
extern AnnulusDEV AD;

//from control.c
extern DeviationVAR DeviationVar;
extern uint8 rampNum;

volatile SpeedParam speedParam;
volatile SpeedInfo speedInfo;
SpeedType speedType = FULL_ACCELE;
BrakeType brakeType = STRIGHT_BRAKE_NORMAL;
uint8 brakeTime = 0;
uint16 speedUpTime = 0;
float speed_accele = 0;
TrackDectionParam trackDectionParam;
uint8 limitFlag = 0;
int maxSpeed;

BodyworkSafetyIndex BSI_INIT, BSI;
uint32 real_Centimeter[2] = {0};
RoadRecorderQueue roadRecorderQueue;

/*************************************************
Function: speedParam_init()
Description: 速度参数结构体初始化
Input: null
Output: null
Return: null
Others: null
Author: ZJUT
*************************************************/
void speedParam_init()
{
    // 速度规划说明
    SP.constantSpeed = 160;

    // 变速的速度
    SP.maxSpeed = 900; // 直道大度
    SP.minSpeed = 700;
    SP.normalSpeed = 840;
    SP.curveSpeed = 740;
    // 变速参数
    SP.speedK = 65; // 二兼系数，用于刹车，越小刹的越快
    SP.speedK2 = 65;// 用于入弯
    SP.annulusSpeedK2 = 65;
    SP.strightSpeedCut = 20;
    SP.switchSpeedTop = 50;
    // 元素
    for (int i = 0; i < 3; i++)
    {
        SP.rampUpSpeed[i] = 580;
        SP.rampOnSpeed[i] = 560;
        SP.rampDownSpeed[i] = 540;
    }
    SP.annulusSpeed = 720;

    SP.annulusMinSpeed = 700;
    SP.garageSpeed = 160; // 出库
    SP.forkSpeed = 160;
    SP.outUCrossSpeed = 150;
    SP.outGarageSpeed = 160;

    SP.brakeEdge_normal = 30;
    SP.brakeEdge_curve = 30;
    SP.brakeEdge_min = 30;

    SP.brigesp5_1=600;
    SP.brigesp5_2=200;
    SP.brigesp5_3=500;
    SP.brigesp5_4=500;

    SP.smallObstaclasp=780;
}

/*************************************************
Function: trackDectionParam_init()
Description: 速度规划结构体初始化
Input: null
Output: null
Return: null
Others: null
Author: ZJUT
*************************************************/
void trackDectionParam_init()
{
    TDP.strightAD = 15;    // 入直道的判断
    TDP.enterCurveAD = 15; // 入弯减速的判断

    TDP.brakeTime = 12;
    TDP.limitTime = 20;

    // 初始化速度info
    // 初始化速度infoinit
    TDP.brakeTest = 0;
    TDP.brakeTop_1 = 57;
    TDP.brakeTop_2 = 56;
    TDP.brakeTop_3 = 52;
    TDP.brakeTop_4 = 51;
    TDP.brakeTop_0 = 49;

    TDP.brakeSpeedTop_1 = 54;
    TDP.brakeSpeedTop_2 = 52;
    TDP.brakeSpeedTop_3 = 51;
    TDP.brakeSpeedTop_4 = 49;
    TDP.brakeSpeedTop_0 = 47;

}

/*************************************************
Function: SpeedInfo_Init()
Description: 速度信息结构体初始化
Input: null
Output: null
Return: null
Others: null
Author: ZJUT
*************************************************/
void SpeedInfo_Init()
{
    SI.varL[0] = 0;
    SI.varL[1] = 0;
    SI.varL[2] = 0;
    SI.varL[3] = 0;

    SI.varR[0] = 0;
    SI.varR[1] = 0;
    SI.varR[2] = 0;
    SI.varL[3] = 0;

    SI.nowSpeed = 0;
    SI.aimSpeed = 0;
    SI.differential = 0;
    SI.aimdifferential = 0;
    SI.preAimSpeed = 0;
    SI.prepreAimSpeed = 0;

    SI.motorPWML = 0;
    SI.motorPWMR = 0;
    SI.diffPWM = 0;
    SI.realSpeedTop = YM;
}

/*************************************************
Function: speed_init()
Description: 速度方面大初始化
Input: null
Output: null
Return: null
Others: null
Author: ZJUT
*************************************************/
void speed_init()
{
    speedParam_init();
    SpeedInfo_Init();
    trackDectionParam_init();
}

///*************************************************
//Function: getAimBrakeSpeed()
// Description: 获取刹车速度
//Input: null
//Output: null
// Return: 刹车速度
// Others: 根据不同刹车类型确speedcut，就昇速度，然后在二次公式基上减掉，就是刹车的度
//Author: ZJUT
//*************************************************/
//int getAimBrakeSpeed()
//{
//    int brakeSpeed;
//    int speedCut;
//    int maxsp;
//
//    uint8 speedTop_TFMINI = getSpeedTopByTFMINI();
//    uint8 realSpeedTop = II.speedTop<speedTop_TFMINI?II.speedTop:speedTop_TFMINI;
//#ifdef BOOM7_QT_DEBUG
//    m->setText_sub("realSpeedTop: ",realSpeedTop);
//#endif
//    switch (brakeType)
//    {
//    case STRIGHT_BRAKE_NORMAL:
//        speedCut = SP.strightSpeedCut;
//        if(II.speedTop >= SP.switchSpeedTop)
//            maxsp = (int16)(SP.normalSpeed - (SP.normalSpeed - SP.curveSpeed) * (YM - II.speedTop) / (YM - SP.switchSpeedTop));
//        else
//            maxsp = SP.curveSpeed;
//        break;
//    case STRIGHT_BRAKE_CURVE:
//        speedCut = SP.strightSpeedCut;
//        maxsp = SP.curveSpeed;
//        break;
//    case MINSP_BRAKE:
//        speedCut = SP.strightSpeedCut;
//        maxsp = SP.minSpeed;
//        break;
//    }
//    brakeSpeed = (int)(maxsp - (maxsp - SP.minSpeed) * DeviationVar.DK * DeviationVar.DK / SP.speedK / SP.speedK) - speedCut;
//    if (brakeSpeed + speedCut < SP.minSpeed)    brakeSpeed = SP.minSpeed - speedCut;
//    if (brakeSpeed + speedCut > SP.normalSpeed)   brakeSpeed = SP.normalSpeed - speedCut;
//#ifdef BOOM7_QT_DEBUG
//    m->setText_sub("getAimBrakeSpeed()",brakeSpeed);
//#endif
//    return brakeSpeed;
//}
//
///*************************************************
//Function: isBrakeFinished(int aimSpeed)
// Description: 判断刹车昐完成
//Input: null
//Output: null
// Return: 刹车昐完成
//Others: null
//Author: ZJUT
//*************************************************/
//uint8 isBrakeFinished(BrakeType brakeType)
//{
//#ifdef BOOM7_QT_DEBUG
//    m->setText_sub("isBrakeFinished()");
//#endif
//    int speed_expected;
//    switch (brakeType)
//    {
//    case STRIGHT_BRAKE_NORMAL:
// 直道减速
//        if(II.speedTop >= SP.switchSpeedTop)
//            speed_expected = (int16)(SP.normalSpeed - (SP.normalSpeed - SP.curveSpeed) * (YM - II.speedTop) / (YM - SP.switchSpeedTop));
//        else
//            speed_expected = SP.curveSpeed;
//        break;
//    case STRIGHT_BRAKE_CURVE:
// 获取GET速度顶部BYtfmini
//        speed_expected = SP.curveSpeed;
//        break;
//    case MINSP_BRAKE:
//        speed_expected = SP.minSpeed;
//        break;
//    }
//#ifdef BOOM7_QT_DEBUG
//    m->setText_sub("expect:",speed_expected);
//    int max = nowSpeedL_SD > nowSpeedR_SD ? nowSpeedL_SD : nowSpeedR_SD;
//    m->setText_sub("now   :",max);
//#endif
//#ifdef BOOM7_QT_DEBUG
//    if((nowSpeedL_SD > nowSpeedR_SD ? nowSpeedL_SD : nowSpeedR_SD) <= speed_expected) return 1;
//#else
//    if((SI.varL[0] > SI.varR[0] ? SI.varL[0] : SI.varR[0]) <= speed_expected) return 1;
//#endif
//    return 0;
//}

uint8 getSpeedTopByTFMINI()
{

    if(fabs(IMU.angle.pitch_a-M_ZERO)>3)
    {
        return YM;
    }
    if(TFMINI_PLUS_DISTANCE*TFMINI_PLUS_STRENGTH<260000)
    {
        return YM;
    }
    else
    {
        uint8 speedTop = YM;
        if(!TFMINI_PLUS_DISTANCE || TFMINI_PLUS_DISTANCE > k2[YY]||TFMINI_PLUS_DISTANCE>=150) return YM;
        for(int row = YY;row>0;row--) if(k2[row]<TFMINI_PLUS_DISTANCE) {speedTop = row; break;}
        return speedTop;
    }
}
/*************************************************
Function: getAimSpeed()
Description: 获取盠速度
Input: null
Output: null
Return: 盠速度
Others: null
Author: ZJUT BOOM7_WRY
*************************************************/
int getAimSpeed()
{
// if(runSpeedMode == CONSTANT_SPEED)
        //return getAimSpeed_constantSpeed();
// 获取GETAIM速度恒定速度
//       return getAimSpeed_normalShift();
// else//变速
        return getAimSpeed_variableSpeed();
//            return myNewGetAimSpeed_variableSpeed();
 //   return 0;
}

/*************************************************
Function: getAimSpeed_constantSpeed()
Description: 盠速度获取--constantSpeed
Input: null
Output: null
Return: 速跑盠速度
Others: null
Author: ZJUT BOOM7_WRY
*************************************************/
int getAimSpeed_constantSpeed()
{
//#ifdef BOOM7_QT_DEBUG
//    m->setText_sub("getAimSpeed_constantSpeed()");
//#endif
    int aimSpeed = SP.constantSpeed;
//    if(IF.ramp)
//    {
// 当定度小于坡道速度的时候，直接用定的速度，不然上坡下坡和车抖动时变成加速了
//       if(SP.constantSpeed<SP.rampUpSpeed[(judgedRampNum-1)%rampNum])
//            aimSpeed = SP.constantSpeed;
//        if(1==IF.ramp)
//          aimSpeed = SP.rampUpSpeed[(judgedRampNum-1)%rampNum];
//       else if(2==IF.ramp)
//            aimSpeed = SP.rampOnSpeed[(judgedRampNum-1)%rampNum];
//        else if(3==IF.ramp)
//            aimSpeed = SP.rampDownSpeed[(judgedRampNum-1)%rampNum];
//    }
// else if(!IF.ramp && (angle.Pitch>8 || angle.Pitch<-6)) //因为舸坡都 提前结束掉状态，以加速世标志，当角度在一定范围内时使
// aimSpeed = SP.rampDownSpeed[(judgedRampNum-1)%judgedRampNum]; //也用下坡速度就 解决了下坡戳出去的问题，因为下坡变速了，甚至判成长直道
//    else if(253==IF.garage || 254==IF.garage || 255==IF.garage)
// 出库
//        aimSpeed = SP.outGarageSpeed;
//    else if(1==IF.garage || 2==IF.garage || 3==IF.garage || 4==IF.garage)
// 判出入库后刹
//        aimSpeed = SP.garageSpeed;
//    else if(5==IF.garage || 6==IF.garage)
// 入库后刹
//        aimSpeed = 40;
//    else if(IF.annulusAnticipation)
//    {
//        if(SP.annulusSpeed<SP.constantSpeed)
//            aimSpeed = SP.annulusSpeed;
//        else
//            aimSpeed = SP.constantSpeed;
//    }
    if(IF.ramp)
    {
        aimSpeed = SP.forkSpeed;
    }
    else if(IF.annulus)
        aimSpeed = SP.annulusSpeed;
//     else if(Get_Tar_Gyro()>30||Get_Tar_Gyro()<-30)
//        aimSpeed = SP.forkSpeed;
//    else if(IF.fork)
//        aimSpeed = SP.forkSpeed;
    else
       aimSpeed=SP.constantSpeed;

    return aimSpeed;

}

/*************************************************
Function: getAimSpeed_normalShift()
Description: 获取GETAIM速度普通shift
Input: null
Output: null
Return: null
Others: null
*************************************************/
int getAimSpeed_normalShift()
{
    int aimSpeed = SP.minSpeed;
    uint16 annulusMinSpeed =  SP.annulusMinSpeed;// 大环加速
    uint8 speedTop_TFMINI = getSpeedTopByTFMINI();
    SI.realSpeedTop = II.speedTop<speedTop_TFMINI?II.speedTop:speedTop_TFMINI;

    uint16 referenceSpeed;
    uint16 minSpeed;
    uint16 speedK2;
    if(IF.ramp)
    {
        if(1==IF.ramp)
            aimSpeed = SP.rampUpSpeed[(judgedRampNum-1)%rampNum];
        else if(2==IF.ramp)
            aimSpeed = SP.rampOnSpeed[(judgedRampNum-1)%rampNum];
        else if(3==IF.ramp)
            aimSpeed = SP.rampDownSpeed[(judgedRampNum-1)%rampNum];
    }
//    else if(253==IF.garage || 254==IF.garage || 255==IF.garage)
// 出库
//        aimSpeed = SP.outGarageSpeed;
//    else if(GL1==IF.garage || GR1==IF.garage|| GL2==IF.garage || GR2==IF.garage)
// 判出入库后刹
//        aimSpeed = SP.garageSpeed;
//    else if( GL3==IF.garage || GR3==IF.garage)
// 入库后缓慢移动至判刹
//        aimSpeed = 40;
    else if(IF.annulusAnticipation)
        aimSpeed = SP.annulusSpeed;
//    else if(IF.obstacle)
//    {
//        if(IF.obstacle!=OL6 && IF.obstacle!=OR6)
//        {
//            aimSpeed = NWI.obstacleOutSpeed[NWI.nowNoWayNum - 1];
//        }
//        else
//        {
//            aimSpeed = NWI.obstacleInSpeed[NWI.nowNoWayNum - 1];
//        }
//    }
//    else if(IF.noWay)
//    {
//        if(IF.noWay <= 4)
//            aimSpeed = NWI.noWaySpeed[NWI.nowNoWayNum - 1];
//    }
    else
    {
        if(IF.annulus)
        {
            referenceSpeed = SP.annulusSpeed;
            minSpeed = annulusMinSpeed;
            speedK2 = SP.annulusSpeedK2;
            aimSpeed = (int16)(referenceSpeed - (referenceSpeed - minSpeed) * DeviationVar.DK * DeviationVar.DK / speedK2 / speedK2);
        }
        else if(SI.realSpeedTop >= SP.switchSpeedTop)
        {
            referenceSpeed = SP.normalSpeed;
            if(SI.realSpeedTop != II.speedTop)
            {
                minSpeed =  SP.rampUpSpeed[(judgedRampNum)%rampNum];// 前面有坡
                aimSpeed = (int16)(referenceSpeed - (referenceSpeed - minSpeed) * (YM - SI.realSpeedTop) / (YM - 30));
            }
            else
            {
                minSpeed = SP.curveSpeed;
                // 兼 高 - 变速范 * speedTop到YM的差 / 设定speedTop到YM的差
                aimSpeed = (int16)(referenceSpeed - (referenceSpeed - minSpeed) * (YM - SI.realSpeedTop) / (YM - SP.switchSpeedTop));
            }
        }
        else
        {
            referenceSpeed = SP.curveSpeed;
            if(SI.realSpeedTop != II.speedTop)
            {
                minSpeed =  SP.rampUpSpeed[(judgedRampNum)%rampNum];// 前面有坡
                aimSpeed = (int16)(referenceSpeed - (referenceSpeed - minSpeed) * (YM - SI.realSpeedTop) / (YM - 30));
            }
            else
            {
                minSpeed = SP.minSpeed;
                speedK2 = SP.speedK2;
                if(insidemap[II.speedTop][myCarMid-1] || insidemap[II.speedTop][myCarMid] || insidemap[II.speedTop][myCarMid+1])
                    aimSpeed = (int16)(referenceSpeed - (referenceSpeed - minSpeed) * (YM - SI.realSpeedTop) / (YM - 30));// 前面有库
                else
                    aimSpeed = (int16)(referenceSpeed - (referenceSpeed - minSpeed) * DeviationVar.DK * DeviationVar.DK / speedK2 / speedK2);
                //                aimSpeed = (int16)(referenceSpeed - (referenceSpeed - minSpeed) * DeviationVar.nowDeviation * DeviationVar.nowDeviation / speedK2 / speedK2);
            }
        }

        // 圆环6状态速度限一次幅
        if(IF.annulusDelay)
        {

            float DK = AD.sumDK / AD.cnt;
            int16 annulusSpeed = (int16)(SP.annulusSpeed - (SP.annulusSpeed - annulusMinSpeed) * DK * DK / SP.annulusSpeedK2 / SP.annulusSpeedK2);
            annulusSpeed = annulusSpeed > annulusMinSpeed ? annulusSpeed : annulusMinSpeed;
            aimSpeed = aimSpeed < annulusSpeed ? aimSpeed : annulusSpeed;
        }
        /* 速度大限 */
        if (aimSpeed < minSpeed)
            aimSpeed = minSpeed;
        if (SI.realSpeedTop >= SP.switchSpeedTop && aimSpeed > SP.normalSpeed)
            aimSpeed = SP.normalSpeed;
        if (SI.realSpeedTop < SP.switchSpeedTop && aimSpeed > SP.curveSpeed)
            aimSpeed = SP.curveSpeed;
    }
    return aimSpeed;
}










int getAimSpeed_variableSpeed()
{

    int aimSpeed = SP.minSpeed;
    uint8 speedTop_TFMINI = getSpeedTopByTFMINI();
    SI.realSpeedTop = II.speedTop<speedTop_TFMINI?II.speedTop:speedTop_TFMINI;

    if(IF.ramp)// 坡道
    {

        if(1==IF.ramp)
            aimSpeed = SP.rampUpSpeed[(judgedRampNum-1)%rampNum];
        else if(2==IF.ramp)
            aimSpeed = SP.rampOnSpeed[(judgedRampNum-1)%rampNum];
        else if(3==IF.ramp)
            aimSpeed = SP.rampDownSpeed[(judgedRampNum-1)%rampNum];
        speedType = NORMAL_SHIFT;
    }


    else if(IF.crossroad == UL2||IF.crossroad == UL3||IF.crossroad == UR2||IF.crossroad == UR3)
    {
        speedType = NORMAL_SHIFT;
        aimSpeed = SP.outUCrossSpeed;
    }
    else if(IF.annulusAnticipation)// 圆环预判
    {

        aimSpeed = SP.annulusSpeed;
        speedType = NORMAL_SHIFT;
    }

    else// 正常变速
    {
        speedType = getSpeedType();
        switch (speedType)
        {
            case NORMAL_SHIFT:
            {

                uint32 referenceSpeed;
                uint32 minSpeed;
                uint32 speedK2;
                if(IF.annulus)
                {

                    referenceSpeed = SP.annulusSpeed;
                    minSpeed = SP.annulusMinSpeed;
                    speedK2 = SP.annulusSpeedK2;
                    aimSpeed = (int16)(referenceSpeed - (referenceSpeed - minSpeed) * DeviationVar.DK * DeviationVar.DK / speedK2 / speedK2);
                }

                else if(SI.realSpeedTop >= SP.switchSpeedTop && !roadRecorderQueue.data->isSCurve)//&& !roadRecorder.isSCurve
                {
                    referenceSpeed = SP.normalSpeed;
                    if(SI.realSpeedTop != II.speedTop)
                    {

                        minSpeed =  SP.rampUpSpeed[(judgedRampNum)%rampNum];// 前面有坡
                        aimSpeed = (int16)(referenceSpeed - (referenceSpeed - minSpeed) * (YM - SI.realSpeedTop) / (YM - 30));
                    }
                    else
                    {

                        minSpeed = SP.curveSpeed;
                        // 兼 高 - 变速范 * speedTop到YM的差 / 设定speedTop到YM的差
                        aimSpeed = (int16)(referenceSpeed - (referenceSpeed - minSpeed) * (YM - SI.realSpeedTop) / (YM - SP.switchSpeedTop));
                    }
                }
                else
                {
                    referenceSpeed = SP.curveSpeed;
                    if(SI.realSpeedTop != II.speedTop)
                    {

                        minSpeed =  SP.rampUpSpeed[(judgedRampNum)%rampNum];// 前面有坡
                        aimSpeed = (int16)(referenceSpeed - (referenceSpeed - minSpeed) * (YM - SI.realSpeedTop) / (YM - 30));
                    }
                    else
                    {

                        minSpeed = SP.minSpeed;
                        speedK2 = SP.speedK2;
                        aimSpeed = (int16)(referenceSpeed - (referenceSpeed - minSpeed) * DeviationVar.DK * DeviationVar.DK / speedK2 / speedK2);
                    }
                }
                // 圆环6状态速度限一次幅
                if(IF.annulusDelay)
                {

                    float DK = AD.sumDK / AD.cnt;
                    int32 annulusSpeed = (int32)(SP.annulusSpeed - (SP.annulusSpeed - SP.annulusMinSpeed) * DK * DK / SP.annulusSpeedK2 / SP.annulusSpeedK2);
                    annulusSpeed = annulusSpeed > SP.annulusMinSpeed ? annulusSpeed : SP.annulusMinSpeed;
                    aimSpeed = aimSpeed < annulusSpeed ? aimSpeed : annulusSpeed;
                }
                /* 速度大限 */
                if (aimSpeed < minSpeed)    aimSpeed = minSpeed;
                if (SI.realSpeedTop >= SP.switchSpeedTop && aimSpeed > SP.normalSpeed)  aimSpeed = SP.normalSpeed;
                if (SI.realSpeedTop < SP.switchSpeedTop && aimSpeed > SP.curveSpeed)    aimSpeed = SP.curveSpeed;

                break;
            }
            // 长直道拉
            case FULL_ACCELE:

                if(roadRecorderQueue.data[roadRecorderQueue.behind - 1].roadElement == LongStraight) aimSpeed = SP.maxSpeed;
                else aimSpeed = SP.normalSpeed;
                // 昐叻在这里调下电机的pid参数
                break;
                // 减速
            case BRAKE:

                aimSpeed = getAimBrakeSpeed();
                // 减速完成后段时间变normalshift
                if (isBrakeFinished(brakeType))
                {

                    ++brakeTime;
                }
                if (brakeTime >= TDP.brakeTime)
                {

                    brakeTime = 0;
                    speedUpTime = 0;
                    speedType = NORMAL_SHIFT;
                }
                break;
            default:

                aimSpeed = SP.minSpeed;
                break;
        }

        int32 maxSpeed = SP.maxSpeed;
        if (aimSpeed > maxSpeed)    aimSpeed = maxSpeed;
    }
    return aimSpeed;
}

/*************************************************
Function: SpeedType getSpeedType()
Description: 速度规划
Input: null
Output: null
Return: 盉速度类型
Others: null
Author: ZJUT BOOM7_WRY
 *************************************************/
SpeedType getSpeedType()
{

    /* 速度规划 */
    uint32 brakeTop, brakeSpeedTop;
    switch (TDP.brakeTest) {
        case 1:
            brakeTop=TDP.brakeTop_1;
            brakeSpeedTop=TDP.brakeSpeedTop_1;
            break;
        case 2:
            brakeTop=TDP.brakeTop_2;
            brakeSpeedTop=TDP.brakeSpeedTop_2;
            break;
        case 3:
            brakeTop=TDP.brakeTop_3;
            brakeSpeedTop=TDP.brakeSpeedTop_3;
            break;
        case 4:
            brakeTop=TDP.brakeTop_4;
            brakeSpeedTop=TDP.brakeSpeedTop_4;
            break;
        default:
            brakeTop=TDP.brakeTop_1;
            brakeSpeedTop=TDP.brakeSpeedTop_1;
            break;
    }
    if (IF.annulusDelay) // 也就昜6状态 出环必有直道 圆环6状态改为出弊
    {

        speedType = NORMAL_SHIFT;
        speedUpTime = 0;
    }
    else if (IF.annulus)
    {

        speedType = NORMAL_SHIFT;
        speedUpTime = 0;
        if (IF.annulus && LAST_IF.annulus == 0)
        {
            limitFlag = 1;
        }
    }
    else if (IF.rampDelay)
    {

        speedType = NORMAL_SHIFT; // rampDelay时给他normalshift,这样叻更快的判出弯加速
        speedUpTime = 0;
    }
    else
    {
        switch (speedType) {
            // 长直冲刺
            case FULL_ACCELE:
                // 结束长直冲刺的各种判捼结果3种，刹车到normalspeed、minspeed、curvespeed

                // 刹车到curve
                if ((roadRecorderQueue.data[roadRecorderQueue.behind - 1].roadElement == EnterLeftCurve
                        || roadRecorderQueue.data[roadRecorderQueue.behind - 1].roadElement == EnterRightCurve
                        || roadRecorderQueue.data[roadRecorderQueue.behind - 1].roadElement == InLeftCurve
                        || roadRecorderQueue.data[roadRecorderQueue.behind - 1].roadElement == InRightCurve))
                {

                    if(maxSpeed >= SP.curveSpeed)
                    {

                        speedType = BRAKE;
                        brakeType = STRIGHT_BRAKE_CURVE;
                        speedUpTime = 0;
                        limitFlag = 1;
                    }
                    else
                    {

                        speedType = NORMAL_SHIFT;
                        speedUpTime = 0;
                        limitFlag = 1;
                    }
                }
                // 刹车到normal
                else if (roadRecorderQueue.data[roadRecorderQueue.behind - 1].roadElement == ShortStraight
                        || II.breakY <= brakeTop
                        || SI.realSpeedTop <= brakeSpeedTop
                        || II.breakY <= TDP.brakeTop_0
                        || SI.realSpeedTop <= TDP.brakeSpeedTop_0
                        || DeviationVar.absDeviation[0] >= TDP.strightAD)
                {
                    if(maxSpeed > SP.normalSpeed + SP.brakeEdge_normal)
                    {

                        speedType = BRAKE;
                        brakeType = STRIGHT_BRAKE_NORMAL;
                        speedUpTime = 0;
                        limitFlag = 1;
                    }
                    else
                    {

                        speedType = NORMAL_SHIFT;
                        speedUpTime = 0;
                        limitFlag = 1;
                    }
                }
                else if(II.speedTop != SI.realSpeedTop)
                {

                    if(maxSpeed > SP.minSpeed + SP.brakeEdge_min)
                    {

                        speedType = BRAKE;
                        brakeType = MINSP_BRAKE;
                        speedUpTime = 0;
                        limitFlag = 1;
                    }
                    else
                    {

                        speedType = NORMAL_SHIFT;
                        speedUpTime = 0;
                        limitFlag = 1;
                    }
                }

                break;
            case NORMAL_SHIFT:
                // 长直加速判的严点，因为速度会给的特判断
                if ((II.breakY >= YY && SI.realSpeedTop >= YY-1 && II.searchLineMid>myCarMid-5 && II.searchLineMid<=II.searchLineMid+5 &&
                        DeviationVar.absDeviation[0] <= TDP.strightAD &&
                        DeviationVar.absDeviation[1] <= TDP.strightAD &&
                        DeviationVar.absDeviation[2] <= TDP.strightAD) && II.speedTop == SI.realSpeedTop)
                {

                    ++speedUpTime;
                }
                else if(speedUpTime) speedUpTime = 0;

                if (speedUpTime >= 3 && 0 == IF.rampDelay) // IF
                {

                    speedType = FULL_ACCELE;
                }
                break;
            case BRAKE:
                if ((II.breakY >= YY-1 && SI.realSpeedTop >= YY-2 && II.searchLineMid>myCarMid-5 && II.searchLineMid<=II.searchLineMid+5 &&
                        DeviationVar.absDeviation[0] <= TDP.strightAD &&
                        DeviationVar.absDeviation[1] <= TDP.strightAD &&
                        DeviationVar.absDeviation[2] <= TDP.strightAD) && II.speedTop == SI.realSpeedTop)
                {

                    ++speedUpTime;
                }
                if (speedUpTime >= 6 && 0 == IF.rampDelay) // IF
                {

                    speedType = FULL_ACCELE;
                    brakeTime = 0;
                }
                break;
        }
    }
    return speedType;
}


/*************************************************
Function: getAimBrakeSpeed()
Description: 获取刹车速度
Input: null
Output: null
Return: 刹车速度
Others: 根据不同刹车类型确speedcut，就昇速度，然后在二次公式基上减掉，就是刹车的度
Author: ZJUT
 *************************************************/
int getAimBrakeSpeed()
{
    int brakeSpeed;
    int speedCut;
    int maxsp;

    uint8 speedTop_TFMINI = getSpeedTopByTFMINI();
    uint8 realSpeedTop = II.speedTop<speedTop_TFMINI?II.speedTop:speedTop_TFMINI;
    switch (brakeType)
    {
        case STRIGHT_BRAKE_NORMAL:
            speedCut = SP.strightSpeedCut;
            if(II.speedTop >= SP.switchSpeedTop)
                maxsp = (int16)(SP.normalSpeed - (SP.normalSpeed - SP.curveSpeed) * (YM - II.speedTop) / (YM - SP.switchSpeedTop));
            else
                maxsp = SP.curveSpeed;
            break;
        case STRIGHT_BRAKE_CURVE:
            speedCut = SP.strightSpeedCut;
            maxsp = SP.curveSpeed;
            break;
        case MINSP_BRAKE:
            speedCut = SP.strightSpeedCut;
            maxsp = SP.minSpeed;
            break;
    }
    brakeSpeed = (int)(maxsp - (maxsp - SP.minSpeed) * DeviationVar.DK * DeviationVar.DK / SP.speedK / SP.speedK) - speedCut;
    if (brakeSpeed + speedCut < SP.minSpeed)    brakeSpeed = SP.minSpeed - speedCut;
    if (brakeSpeed + speedCut > SP.normalSpeed)   brakeSpeed = SP.normalSpeed - speedCut;
    return brakeSpeed;
}

/*************************************************
Function: isBrakeFinished(int aimSpeed)
Description: 判断刹车昐完成
Input: null
Output: null
Return: 刹车昐完成
Others: null
Author: ZJUT
 *************************************************/
uint8 isBrakeFinished(BrakeType brakeType)
{

    int speed_expected;
    switch (brakeType)
    {
        case STRIGHT_BRAKE_NORMAL:
            // 直道减速
            if(II.speedTop >= SP.switchSpeedTop)
                speed_expected = (int16)(SP.normalSpeed - (SP.normalSpeed - SP.curveSpeed) * (YM - II.speedTop) / (YM - SP.switchSpeedTop));
            else
                speed_expected = SP.curveSpeed;
            break;
        case STRIGHT_BRAKE_CURVE:
            // 初始化recoder队列
            speed_expected = SP.curveSpeed;
            break;
        case MINSP_BRAKE:
            speed_expected = SP.minSpeed;
            break;
    }

    if(maxSpeed <= speed_expected) return 1;
    return 0;
}















/*********************/
// 评估跆的指
int low2carmid, mid2carmid, high2carmid, k_ml, k_hm, k_ml_abs, k_hm_abs, k, k_abs, sumOfCenter, range_midline;
int low = 0, mid = 40, high = 50;
int release = 0;
void RecoderQueue_init(RoadRecorderQueue *q, RoadRecord *road)
{
    q->front = 0;
    q->behind = 0;
    q->data = road;
    q->data->roadElement = UnKnown;
    q->data->roadParm.length = 0;
    q->data->roadParm.curvetype = Null;

}

uint8 RecoderFullQueue(RoadRecorderQueue *q)
{
    return q->front == ((q->behind + 1) % RoadRecord_SIZE);
}

uint8 RecoderEmptyQueue(RoadRecorderQueue *q)
{
    return q->front == q->behind;
}

uint8 RecoderPushQueue(RoadRecorderQueue *q, RoadElement x, RoadParm y)
{
    if (RecoderFullQueue(q))
        return 0;
    RoadRecord a;
    a.roadElement = x;
    a.roadParm.length = y.length;
    a.roadParm.curvetype = y.curvetype;
    q->data[q->behind] = a;
    q->behind = (q->behind + 1) % RoadRecord_SIZE;
    return 1;
}

RoadRecord RecoderPopQueue(RoadRecorderQueue *q)
{
    if (RecoderEmptyQueue(q))
    {
        RoadRecord a;
        a.roadElement = UnKnown;
        a.roadParm.length = 0;
        a.roadParm.curvetype = Null;
        return a;
    }
    RoadRecord ret = q->data[q->front];
    q->front = (q->front + 1) % RoadRecord_SIZE;
    return ret;
}

void recordRoad()
{
    RoadRecord before;
    if(roadRecorderQueue.behind == 0)
    {
        before = roadRecorderQueue.data[roadRecorderQueue.behind];
    }
    else
    {
        before = roadRecorderQueue.data[roadRecorderQueue.behind - 1];
    }
//    qout << "Before" << roadRecorderQueue.data[roadRecorderQueue.behind - 1].roadElement;
    RoadElement nowRoadElement = UnKnown;
    RoadParm nowRoadParm;
    nowRoadParm.length = 0;
    nowRoadParm.curvetype =Null;
    // 先算avedeviation，拿来判出弯和入弚
    DeviationVar.aveDeviation = DeviationVar.nowDeviation;

    //    if(DeviationVar.aveDeviation>SERVO_PWM_MAX) DeviationVar.aveDeviation = SERVO_PWM_MAX;
    //    if(DeviationVar.aveDeviation<-SERVO_PWM_MIN) DeviationVar.aveDeviation = -SERVO_PWM_MIN;
    DeviationVar.absDeviation[4] = DeviationVar.absDeviation[3];
    DeviationVar.absDeviation[3] = DeviationVar.absDeviation[2];
    DeviationVar.absDeviation[2] = DeviationVar.absDeviation[1];
    DeviationVar.absDeviation[1] = DeviationVar.absDeviation[0];
    DeviationVar.absDeviation[0] = abs((int)DeviationVar.aveDeviation);
    // DeviationVar.absDeviation[0] = abs((int)DeviationVar.nowDeviation);

    // diff昁巚变化 昿次减上一
    DeviationVar.diffDeviation[4] = DeviationVar.diffDeviation[3];
    DeviationVar.diffDeviation[3] = DeviationVar.diffDeviation[2];
    DeviationVar.diffDeviation[2] = DeviationVar.diffDeviation[1];
    DeviationVar.diffDeviation[1] = DeviationVar.diffDeviation[0];
    DeviationVar.diffDeviation[0] = DeviationVar.absDeviation[0] - DeviationVar.absDeviation[1];

    // 下面有些指标昊杔的，他们判道跱型用为为主，我仲有系统的判，速度规划用AveDeviation，现在想试试系统的判会不会好

    // 相邻两为偏差
    sumOfCenter = 0;
    // 为占横向范
    range_midline = 0;
    int max = 0, min = XM;
    for (uint8 j = 0; j < 40; j++)
    {
        sumOfCenter += (II.midline[j + 1] - II.midline[j]);
        if (II.midline[j] < min)
            min = II.midline[j];
        if (II.midline[j] > max)
            max = II.midline[j];
    }
    range_midline = max - min;
    sumOfCenter = abs(sumOfCenter);

    // 底部，中间和高各找点，计算在横向实际差了少cm，杭电是用点数的，且昏固定行，我们不太适合
    // 因为我们没为很的理过，中线很容易不完整，不能取固定，找硚行，做差会因找的行不同参数不同，改进
    min = XM;
    // 底部点，有时候最低会没有扫到线，理下
    for (uint8 i = 0; i < 5; i++)
        if (II.midfindflag[i])
        {
            low = i;
            break;
        }
    for (uint8 i = 0; i < 5; i++)
        if (II.leftfindflag[i] && II.rightfindflag[i])
        {
            low = i;
            break;
        }
    if (low == 0 && !II.midfindflag[0])
    {
        II.midfindflag[0] = 1;
        II.midline[0] = LAST_II.midline[0];
    }
    // 丗点，图像七图像宽度小的那
    for (uint8 row = 35; row < 45 && row < II.breakY - 2; row++)
        if (II.leftfindflag[row] && II.rightfindflag[row])
        {
            uint8 width = II.rightline[row] - II.leftline[row];
            if (width < min)
            {
                mid = row;
                min = width;
            }
        }
    if (mid > II.breakY)
        mid = II.breakY;
    // 高点，图像高部与中部点巷大的
    if (high > II.breakY)
        high = II.breakY;
    max = 0;
    for (uint8 row = mid; row < II.breakY && row < mid + 10; row++)
        if (II.midfindflag[row])
        {

            int diff = abs((int)II.midline[row] - (int)II.midline[mid]);
            if (diff > max)
            {
                max = diff;
                high = row;
            }
        }
    // 找完点开始算评估跆的一些指
    low2carmid = (int)II.midline[low] - myCarMid;
    mid2carmid = (int)II.midline[mid] - myCarMid;
    high2carmid = (int)II.midline[high] - myCarMid;
    k_ml = (int)(k1[low] * low2carmid - k1[mid] * mid2carmid);
    k_hm = (int)(k1[mid] * mid2carmid - k1[high] * high2carmid);
    k_ml_abs = abs(k_ml);
    k_hm_abs = abs(k_hm);
    k = k_ml + k_hm;
    k_abs = abs(k);
#ifdef BOOM9_QT_DEBUG_
    qout << low2carmid << mid2carmid << high2carmid;
    qout << "low" << low << "mid" << mid << "high" << high;
    qout << "range_midline" << range_midline << "sumOfCenter" << sumOfCenter;
    qout << "k_ml" << k_ml << "k_hm" << k_hm;
#endif

    if (IF.annulus || IF.smallObstacla || IF.ramp || IF.crossroad || IF.garage)
        nowRoadElement = recordElementType();
    else
    {
        switch (before.roadElement)
        {
        case UnKnown:
            nowRoadElement = roadTypeJudge_normal();
            break;
        case Normal:
            nowRoadElement = roadTypeJudge_normal();
            break;
        case LeftAnnulus:
            nowRoadElement = roadTypeJudge_normal();
            break;
        case RightAnnulus:
            nowRoadElement = roadTypeJudge_normal();
            break;
        case LeftObstacle:
            nowRoadElement = roadTypeJudge_normal();
            break;
        case RightObstacle:
            nowRoadElement = roadTypeJudge_normal();
            break;
        case outGarage:
            nowRoadElement = roadTypeJudge_normal();
            break;
        case SharpRamp:
            nowRoadElement = roadTypeJudge_normal();
            break;
        case SmoothRamp:
            nowRoadElement = roadTypeJudge_normal();
            break;
        case Cross:
            nowRoadElement = roadTypeJudge_normal();
            break;
        case LongStraight:
            nowRoadElement = roadTypeJudge_lStraight();
            break;
        case ShortStraight:
            nowRoadElement = roadTypeJudge_sStraight();
            break;
        case EnterLeftCurve:
            nowRoadElement = roadTypeJudge_enterCorner(goLeft);
            break;
     //   case InLeftCurve:
      //      nowRoadElement = roadTypeJudge_inCorner(goLeft);
      //      break;
        case OutLeftCurve:
            nowRoadElement = roadTypeJudge_outCorner(goLeft);
            break;
        case EnterRightCurve:
            nowRoadElement = roadTypeJudge_enterCorner(goRight);
            break;
        case InRightCurve:
            nowRoadElement = roadTypeJudge_inCorner(goRight);
            break;
        case OutRightCurve:
            nowRoadElement = roadTypeJudge_outCorner(goRight);
            break;
        default:
            break;
        }
    }
//    qout << "now" << nowRoadElement;
    if (nowRoadElement != before.roadElement)
    {
        nowRoadParm.length = real_Centimeter[0];
        RecoderPushQueue(&roadRecorderQueue, nowRoadElement, nowRoadParm);
//        qout << roadRecorderQueue.data[roadRecorderQueue.behind - 1].roadElement;

    }
    // 判下S弯,判出s弐10帧之内为s弊
    static int sCurveDelay = 10;
    if(nowRoadElement != LongStraight && nowRoadElement != ShortStraight && !IF.crossroad && !IF.ramp && !IF.annulus && !IF.garage)
    {
        uint8 sCurve = isSCurve();
        if(sCurve)
        {
            sCurveDelay = 10;
            roadRecorderQueue.data->isSCurve = 1;
        }
        else if(sCurveDelay)
        {
            sCurveDelay--;
            roadRecorderQueue.data->isSCurve = 1;
        }
        else roadRecorderQueue.data->isSCurve = 0;
    }
    else
    {
        sCurveDelay = 10;
        roadRecorderQueue.data->isSCurve = 0;
    }
}

RoadElement recordElementType()
{
    if (IF.annulus == AL1 || IF.annulus == AL2 || IF.annulus == AL3 || IF.annulus == AL4 || IF.annulus == AL5 || IF.annulus == AL6)
        return LeftAnnulus;
    else if (IF.annulus == AR1 || IF.annulus == AR2 || IF.annulus == AR3 || IF.annulus == AR4 || IF.annulus == AR5 || IF.annulus == AR6)
        return RightAnnulus;
    else if (IF.smallObstacla == OL1 || IF.smallObstacla == OL2 || IF.smallObstacla == OL3)
        return LeftObstacle;
    else if (IF.smallObstacla == OR1 || IF.smallObstacla == OR2 || IF.smallObstacla == OR3)
        return RightObstacle;
    else if (IF.crossroad)
        return Cross;
    else if (IF.ramp)
        return SharpRamp;
    return UnKnown;
}

/*************************************************
Function: RoadType roadTypeJudge_normal()
Description: 判断昐该从舷况转换至特殊跆
Input: null
Output: null
Return: 返回函数执行结果或判断结果
Others: null
Author: BOOM7 SAMURAI_WRY
*************************************************/
RoadElement roadTypeJudge_normal()
{
    if (IF.annulus || IF.smallObstacla || IF.ramp || IF.crossroad || IF.garage)
        return recordElementType();
    uint8 straight = isStraight();
    if (straight == 1)
        return LongStraight;
    else if (straight == 2)
        return ShortStraight;
    uint8 enterCorner = isEnterCorner();
    if (enterCorner == goLeft)
        return EnterLeftCurve;
    else if (enterCorner == goRight)
        return EnterRightCurve;
    uint8 inCorner = isInCorner();
    if (inCorner == goLeft)
        return InLeftCurve;
    else if (inCorner == goRight)
        return InRightCurve;
    return UnKnown;
}

/*************************************************
Function: RoadType roadTypeJudge_lStraight()
Description: 判断昐该从长直道状态转
Input: null
Output: null
Return: 返回函数执行结果或判断结果
Others: null
Author: BOOM7 SAMURAI_WRY
*************************************************/
RoadElement roadTypeJudge_lStraight()
{
    if (IF.annulus || IF.smallObstacla || IF.ramp || IF.crossroad || IF.garage)
        return recordElementType();
    if (k_ml_abs <= 20 && DeviationVar.aveDeviation < 15 && range_midline <= 10 && (BSI.status == SAFE || BSI.status == VERY_SAFE || BSI.status == NORMAL)) // 长直
    {
        if (BSI.status != NORMAL && sumOfCenter <= 4 && (k2[II.speedTop] > 120 || II.speedTop == YM))// && LI.segCnt == 1 && RI.segCnt == 1
            return LongStraight;
        // 判断roadtypejudgeSstraight
        else if (k2[II.speedTop] > 100)
            return ShortStraight;
    }

    uint8 enterCorner = isEnterCorner();
    if (enterCorner == goLeft)
        return EnterLeftCurve;
    else if (enterCorner == goRight)
        return EnterRightCurve;
    uint8 inCorner = isInCorner();
    if (inCorner == goLeft)
        return InLeftCurve;
    else if (inCorner == goRight)
        return InRightCurve;
    if (DeviationVar.aveDeviation > 30 || k2[II.speedTop] < 100)
        return Normal;
    return UnKnown;
}

/*************************************************
Function: RoadType roadTypeJudge_sStraight()
Description: 判断roadtypejudgeSstraight
Input: null
Output: null
Return: 返回函数执行结果或判断结果
Others: null
Author: BOOM7 SAMURAI_WRY
*************************************************/
RoadElement roadTypeJudge_sStraight()
{
    if (IF.annulus || IF.smallObstacla || IF.ramp || IF.crossroad || IF.garage)
        return recordElementType();
    uint8 straight = isStraight();
    if (straight == 1)
        return LongStraight;
    else if (straight == 2)
        return ShortStraight;
    uint8 enterCorner = isEnterCorner();
    if (enterCorner == goLeft)
        return EnterLeftCurve;
    else if (enterCorner == goRight)
        return EnterRightCurve;
    uint8 inCorner = isInCorner();
    if (inCorner == goLeft)
        return InLeftCurve;
    else if (inCorner == goRight)
        return InRightCurve;
    if (DeviationVar.aveDeviation > 30 || k2[II.speedTop] < 100)
        return Normal;
    return UnKnown;
}

/*************************************************
Function: RoadType roadTypeJudge_enterCorner(uint8 dir)
Description: 判断昐该从弆轍状态
Input: null
Output: null
Return: 昐该从出弯轍状态
Others: null
Author: BOOM7 SAMURAI_WRY
*************************************************/
RoadElement roadTypeJudge_enterCorner(uint8 dir)
{
    if (dir == goRight)
    {
        if (isInCorner() == goRight)
            return InRightCurve;
        if (isEnterCorner() == goLeft)
            return EnterLeftCurve;
        uint8 enterCorner = isEnterCorner();
        if (enterCorner == goLeft)
            return EnterLeftCurve;
        else if (enterCorner == goRight)
            return EnterRightCurve;
        else if (k2[II.speedTop] > 160 || II.speedTop == YM || II.rnum_all > II.lnum_all + 200)
            return Normal;
        return EnterRightCurve;
    }
    else if (dir == goLeft)
    {
        if (isInCorner() == goLeft)
            return InLeftCurve;
        if (isEnterCorner() == goRight)
            return EnterRightCurve;
        uint8 enterCorner = isEnterCorner();
        if (enterCorner == goLeft)
            return EnterLeftCurve;
        else if (enterCorner == goRight)
            return EnterRightCurve;
        else if (k2[II.speedTop] > 160 || II.speedTop == YM || II.lnum_all > II.rnum_all + 200)
            return Normal;
        return EnterLeftCurve;
    }
    return UnKnown;
}

/*************************************************
Function: RoadType roadTypeJudge_inCorner(uint8 dir)
Description: 判断昐该从弆轍状态
Input: null
Output: null
Return: 昐该从出弯轍状态
Others: null
Author: BOOM7 SAMURAI_WRY
*************************************************/
RoadElement roadTypeJudge_inCorner(uint8 dir)
{

    if (dir == goLeft)
    {
        if (isOutCorner(goLeft))
            return OutLeftCurve;
        if (isEnterCorner() == goRight)
            return EnterRightCurve;
        uint8 inCorner = isInCorner();
        if (inCorner == goLeft)
            return InLeftCurve;
        else if (inCorner == goRight)
            return InRightCurve;
        else if (DeviationVar.absDeviation[0] < 20 && (k2[II.speedTop] > 100 || II.speedTop == YM || (II.breakY > 50 && II.searchLineMid > myCarMid - 4)))
            return Normal;
        return InLeftCurve;
    }
    else if (dir == goRight)
    {
        if (isOutCorner(goRight))
            return OutRightCurve;
        if (isEnterCorner() == goLeft)
            return EnterLeftCurve;
        uint8 inCorner = isInCorner();
        if (inCorner == goLeft)
            return InLeftCurve;
        else if (inCorner == goRight)
            return InRightCurve;
        else if (DeviationVar.absDeviation[0] < 20 && (k2[II.speedTop] > 100 || II.speedTop == YM || (II.breakY > 50 && II.searchLineMid < myCarMid + 4)))
            return Normal;
        return InRightCurve;
    }
    return UnKnown;
}

/*************************************************
Function: RoadType roadTypeJudge_outCorner(uint8 dir)
Description: 判断昐该从出弯轍状态
Input: null
Output: null
Return: 昐该从出弯轍状态
Others: null
Author: BOOM7 SAMURAI_WRY
*************************************************/
RoadElement roadTypeJudge_outCorner(uint8 dir)
{
    ++release;
    if (IF.annulus || IF.smallObstacla || IF.ramp || IF.crossroad || IF.garage)
        return recordElementType();
    if (dir == goRight)
    {
        uint8 straight = isStraight();
        if (straight == 1)
            return LongStraight;
        else if (straight == 2)
            return ShortStraight;
        uint8 enterCorner = isEnterCorner();
        if (enterCorner == goLeft)
            return EnterLeftCurve;
        else if (enterCorner == goRight)
            return EnterRightCurve;
        uint8 inCorner = isInCorner();
        if (inCorner == goLeft)
            return InLeftCurve;
        else if (inCorner == goRight)
            return InRightCurve;
    }
    else if (dir == goLeft)
    {
        uint8 straight = isStraight();
        if (straight == 1)
            return LongStraight;
        else if (straight == 2)
            return ShortStraight;
        uint8 enterCorner = isEnterCorner();
        if (enterCorner == goLeft)
            return EnterLeftCurve;
        else if (enterCorner == goRight)
            return EnterRightCurve;
        uint8 inCorner = isInCorner();
        if (inCorner == goLeft)
            return InLeftCurve;
        else if (inCorner == goRight)
            return InRightCurve;
    }
    if (release > 20)
    {
        release = 0;
        return Normal;
    }
    return UnKnown;
}
/*************************************************
Function: uint8 isStraight()
Description: 判直
Input: null
Output: null
Return: 返回函数执行结果或判断结果
Others: null
Author: BOOM7 SAMURAI_WRY
*************************************************/
uint8 isStraight()
{
    if (k_ml_abs <= 10 && DeviationVar.aveDeviation < 10 && (BSI.status == SAFE || BSI.status == VERY_SAFE || BSI.status == NORMAL)) // 状态
    {
        if (BSI.status != NORMAL && IF.crossroad && (k2[II.speedTop] > 140 || II.speedTop == YM))// && LI.segCnt == 1 && RI.segCnt == 1
            return 1;
        if (BSI.status != NORMAL && sumOfCenter <= 4 && range_midline <= 5 && (k2[II.speedTop] > 140 || II.speedTop == YM))//&& LI.segCnt == 1 && RI.segCnt == 1)
            return 1;
        // 判断ISentercorner
        else if (k_hm_abs < 30 && (k2[II.speedTop] > 100 || II.speedTop == YM))
            return 2;
    }
    return 0;
}

/*************************************************
Function: uint8 isEnterCorner()
Description: 判断昐为入弯
Input: 方向
Output: null
Return: null
Others: 昐为入弯
Author: BOOM7 SAMURAI_WRY
*************************************************/
uint8 isEnterCorner()
{
    static uint8 cnt = 0;                                                                                                                         // 52
    if ((k_abs > 25 && k2[II.speedTop] <= 120 && ((high - mid > 1 && k_hm_abs > 20) || (k_ml_abs > 15 && aveDev_same_trend_in_n_frames(goUp, 3))))
        || DeviationVar.nowDeviation > 20 || DeviationVar.nowDeviation < -20) // NOWdeviation
    {
        cnt++;
        if (cnt > 2 && k > 0 && II.num_lm == 1 && II.num_rm == 1 && II.start_lm[0] < 10 && II.start_rm[0] < 10 && II.rnum_all > 500)
            return goLeft;
        if (cnt > 2 && k < 0 && II.num_lm == 1 && II.num_rm == 1 && II.start_lm[0] < 10 && II.start_rm[0] < 10 && II.lnum_all > 500)
            return goRight;
    }
    else
        cnt = 0;
    return 0;
}

/*************************************************
Function: uint8 isInCorner()
Description: 判断昐在弯道内
Input: 方向
Output: null
Return: null
Others: 速度规划相关说明
Author: BOOM7 SAMURAI_WRY
*************************************************/
uint8 isInCorner()
{
    if (aveDev_same_trend_in_n_frames(goDown, 3))
        return 0;
    if (k_abs > 25 && k2[high] <= 120)
    {
        if (k > 0 && II.lnum_all < 50 && abs(kbright[0]) > 0.8)
            return goLeft;
        if (k < 0 && II.rnum_all < 50 && abs(kbleft[0]) > 0.8)
            return goRight;
    }
    if (k_abs > 30 && k2[high] <= 120 /*&& !II.dnum_all && !II.inum_all */ && DeviationVar.absDeviation[0] > 30)
    {
        if (k > 0 && II.lnum_all < 50 && II.rnum_all > 750 && abs(kbright[0]) > 0.8)
            return goLeft;
        if (k < 0 && II.rnum_all < 50 && II.lnum_all > 750 && abs(kbleft[0]) > 0.8)
            return goRight;
    }
    return 0;
}

/*************************************************
Function: uint8 isOutCorner(uint8 dir)
Description: 判断昐为出弯
Input: 方向
Output: null
Return: null
Others: 速度规划相关说明
Author: BOOM7 SAMURAI_WRY
*************************************************/
uint8 isOutCorner(uint8 dir)
{
    if (aveDev_same_trend_in_n_frames(goDown, 3) && (II.breakY > 52 || II.top > 55))
    {
        if ((k > 0 && dir == goLeft && abs(kbright[0]) < 0.5) || (k < 0 && dir == goRight && abs(kbleft[0]) < 0.5))
            return 1;
    }
    return 0;
}

/*************************************************
Function: uint8 isSCurve()
Description: 判断昐为S弯
Input: 方向
Output: null
Return: null
Others: 昐为S弯
Author: BOOM7 SAMURAI_WRY
*************************************************/
uint8 isSCurve()
{
    int p1, p2, p3;
    int dist1, dist2, dist3;
    int maxDist1 = 0, maxDist2 = 0, maxDist3 = 0;
    for (uint8 i = low + 1; i < mid; i++)
    {
        dist1 = abs((int)II.midline[low] - (int)II.midline[i]);
        dist2 = abs((int)II.midline[mid] - (int)II.midline[i]);
        dist3 = abs((int)II.midline[high] - (int)II.midline[i]);
        // 注意>= 两个 >，我想找纵向距也最远的
        if (dist1 >= maxDist1)
        {
            maxDist1 = dist1;
            p1 = i;
        }
        if (dist2 > maxDist2)
        {
            maxDist2 = dist2;
            p2 = i;
        }
        if (dist3 > maxDist3)
        {
            maxDist3 = dist3;
            p3 = i;
        }
    }
#ifdef BOOM7_QT_DEBUG_RECORDER
    qout << "p1" << p1 << "dist" << maxDist1 << "|| p2" << p2 << "dist" << maxDist2 << "|| p3" << p3 << "dist" << maxDist3;
#endif
    // 接下来点进行分
    int point_low = YM, point_high = YM, point_turning = YM;
    if (maxDist1 > 3 && maxDist3 > 3 && abs(p1 - p3) < 15)
    {
        point_low = low;
        point_high = high;
        point_turning = (p1 + p3) / 2;
    }
    if (maxDist1 > 3 && maxDist2 > 3 && abs(p1 - p2) < 10)
    {
        point_low = low;
        point_high = mid;
        point_turning = (p1 + p2) / 2;
    }
//    if(maxDist2>3 && maxDist3>maxDist2 && p2 == p3 && p2>10)
//    {
//        point_low = low;
//        point_high = mid;
//        point_turning = (p1 + p2)/2;
//    }
#ifdef BOOM7_QT_DEBUG_RECORDER
    qout << "p_l" << point_low << "p_turn" << point_turning << "p_h" << point_high;
#endif
    if (point_low == YM)
        return 0;
    uint8 trend_low2turning = getMidlineTurningTrend(point_low, point_turning);
    uint8 trend_turning2high = getMidlineTurningTrend(point_turning, point_high);
#ifdef BOOM7_QT_DEBUG_RECORDER
    qout << "trend_l2t" << trend_low2turning << "trend_t2h" << trend_turning2high;
#endif
    if (trend_low2turning && trend_turning2high && trend_low2turning != trend_turning2high)
        return 1;
    return 0;
}

uint8 getMidlineTurningTrend(int p_low, int p_high)
{
    uint8 aimTrend = 0, judgedTrend = 0;
    if (II.midline[p_low] < II.midline[p_high])
        aimTrend = goRight;
    else if (II.midline[p_low] > II.midline[p_high])
        aimTrend = goLeft;
    else
        return 0;

    int cnt_increasing = 0, cnt_decreasing = 0;
    for (uint8 row = p_low; row < p_high; row++)
    {
        if (II.midline[row + 1] > II.midline[row])
            cnt_increasing++;
        if (II.midline[row + 1] < II.midline[row])
            cnt_decreasing++;
    }
    if (cnt_increasing > cnt_decreasing)
        if (cnt_decreasing == 0 || (float)cnt_increasing / (float)cnt_decreasing > 1.5)
            judgedTrend = goRight;
    if (cnt_increasing < cnt_decreasing)
        if (cnt_increasing == 0 || (float)cnt_decreasing / (float)cnt_increasing > 1.5)
            judgedTrend = goLeft;
    if (judgedTrend == aimTrend)
        return aimTrend;
    return 0;
}
/*************************************************
Function: uint8 aveDev_same_trend_in_n_frames(uint8 dir,uint8 n)
Description: 判断几帧内是否偏巒或减
Input: null
Output: null
Return: 返回函数执行结果或判断结果
Others: null
Author: BOOM7 SAMURAI_WRY
*************************************************/
uint8 aveDev_same_trend_in_n_frames(uint8 dir, uint8 n)
{
    if (dir == goUp)
    {
        for (uint8 i = 0; i < n; i++)
            if (DeviationVar.diffDeviation[i] < 0)
                return 0;
        return 1;
    }
    else if (dir == goDown)
    {
        for (uint8 i = 0; i < n; i++)
            if (DeviationVar.diffDeviation[i] > 0)
                return 0;
        return 1;
    }
    return 0;
}
/*************************************************
Function: bodyworkSafetyAssess()
Description: bodyworksafetyassess
Input: null
Output: null
Return: null
Others: null
*************************************************/
void bodyworkSafetyAssess()
{
    // 找车躺与basemap和控制线的
    uint8 left = YM, right = YM;
    for (uint8 row = 0; row < YM; row++)
    {
        if ((basemap[row][(int)(bodyworkLine_left[row] + 1)] || leftmap[row][(int)(bodyworkLine_left[row] + 1)]) && left == YM)
            left = row;
        if ((basemap[row][(int)(bodyworkLine_right[row] - 1)] || rightmap[row][(int)(bodyworkLine_right[row] - 1)]) && right == YM)
            right = row;
    }
    // 交点2.2m以上，非常安

    if (left == YM && right == YM)
        BSI.status = VERY_SAFE;
    else
    {
        uint8 dir, lower;

        if (left > right)
        {
            dir = goRight;
            lower = right;
        }
        else
        {
            dir = goLeft;
            lower = left;
        }
        //        qout<<dir<<lower<<k2[lower]<<bodyworkLine_right[lower]+0.5<<basemap[lower][(int)(bodyworkLine_right[lower]+0.5)]<<rightmap[lower][(int)(bodyworkLine_right[lower]+0.5)];
        if (k2[lower] > 200)
            BSI.status = VERY_SAFE;
        else if (k2[lower] > 80)
            BSI.status = SAFE;
        else if (k2[lower] > 40)
            BSI.status = NORMAL;
        else if (k2[lower] > 20)
        {
            if (dir == goLeft)
                BSI.status = DANGEROUS_LEFT;
            else if (dir == goRight)
                BSI.status = DANGEROUS_RIGHT;
        }
        else if (k2[lower] > 0)
        {
            if (dir == goLeft)
                BSI.status = VERY_DANGEROUS_LEFT;
            else if (dir == goRight)
                BSI.status = VERY_DANGEROUS_RIGHT;
        }
    }
}
