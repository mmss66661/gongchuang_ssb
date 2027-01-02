/* 主机模拟中断、总线与执行器，走真实协议和 Robot_Poll 调度。 */
#include "robot.h"
#include "robot_devices.h"
#include "robot_uart.h"
#include "arm_encoder.h"
#include "arm_travel.h"
#include "arm_calibration.h"
#include "arm_limit.h"
#include "calibration_store.h"
#include "damiao.h"
#include "gpio.h"
#include "hwt101.h"
#include "zdt_stepper.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static uint32_t tick;
static uint8_t buttons;
static uint16_t phase[7]={0,0,0,0,0,50300,48000};
static uint8_t motorStatus[7];
static int32_t xJogBias;
static int64_t counts[7];
static int32_t offsets[7];
static int32_t queued[5];
static uint32_t driveReadyMs;
static bool drivePending, displayedHostOnline;
static uint8_t missedWheel, timeoutWheel;
static int32_t endError;
static unsigned rpm, servo, jog, stops;
static unsigned liftMoves, wheelMoves, trayMoves;
static unsigned yawWrites;
static bool failStop, stale;
static bool savedAxes, pairWhenIdle, savedLimitX;
static ArmAxis savedLimitAxis;
static int64_t xInnerCounts, xOuterCounts;
static bool xLimitMotion;
static uint8_t disabledAxes;
static unsigned enableCount;
static DmFeedback dm={.online=true,.angleValid=true,.positionMode=true,.state=1,.positionRad=-3.14f,.maxRad=12.5f};
static const char *rx="";
static char tx[2048];
volatile uint8_t zdt_dbg_last_reply[8];
volatile uint32_t zdt_dbg_last_hal_status;
uint32_t HAL_GetTick(void){return tick;}
void HAL_Delay(uint32_t n){tick+=n;}
uint8_t GPIO_ReadKeys(void){return buttons;}
void DM_Init(void){}
void DM_Poll(void){++dm.sequence;}
DmFeedback DM_Read(void){return dm;}
bool DM_Enable(void){dm.state=1;return true;}
bool DM_Position(float p,float v){
    assert(v>0&&fabsf(p)<=dm.maxRad);
    dm.positionRad=p;
    yawWrites++;
    return true;
}
bool DM_Stop(void){dm.state=0;return !failStop;}
void RobotUart_Init(void){}
void RobotUart_ServiceTx(void){}
bool RobotUart_Read(RobotPort p,uint8_t *v){if(p!=HOST_PORT||!*rx)return false;*v=*rx++;return true;}
bool RobotUart_LostData(RobotPort p){return false;}
bool RobotUart_Send(const char *s,unsigned n){
    assert(n==strlen(s)&&strlen(tx)+n<sizeof(tx));strcat(tx,s);return true;
}
void Display_Init(void){}
void Display_SetCounts(uint16_t a,uint16_t b){}
HAL_StatusTypeDef Display_Poll(void){return HAL_OK;}
HAL_StatusTypeDef Display_Write(const char *s,uint16_t a,uint16_t b){return HAL_OK;}
void StatusDisplay_Poll(bool b,Command c,uint32_t id,uint8_t count){displayedHostOnline=b;}
void HWT101_Reset(void){}
void HWT101_Feed(uint8_t b,uint32_t ms){}
void HWT101_SetMotion(bool b,uint32_t ms){}
HWT101_Sample HWT101_Read(uint32_t ms){return (HWT101_Sample){.yawValid=true,.yawMs=ms};}
void CalibrationStore_Load(ArmAxis *savedLift, ArmAxis *savedReach)
{
    if (savedLimitX)
    {
        savedReach->minMm = savedLimitAxis.minMm;
        savedReach->maxMm = savedLimitAxis.maxMm;
        savedReach->mmPerRev = savedLimitAxis.mmPerRev;
        return;
    }
    if (!savedAxes) return;
    savedLift->minMm = 18;
    savedLift->maxMm = 68;
    savedReach->minMm = 121;
    savedReach->maxMm = 153;
}
bool CalibrationStore_Save(const ArmAxis *a){return true;}
bool CalibrationStore_SaveLimitX(const ArmAxis *a)
{
    if (!a) return false;
    savedLimitAxis = *a;
    savedLimitX = true;
    return true;
}
bool CalibrationStore_HasLimitX(void){return savedLimitX;}
bool CalibrationStore_GripReady(void){return true;}
bool CalibrationStore_ClearGrip(void){return true;}
bool CalibrationStore_SaveAngle(ServoPoint p,uint16_t d){return true;}
uint16_t CalibrationStore_GetAngle(ServoPoint p){const uint16_t values[]={180,90,0,0,270,154,37};return values[p];}
bool Servo_InRange(ServoId id,int angle){return angle>=0&&angle<=270;}
uint16_t Servo_Commanded(ServoId id){return 90;}
void Servo_Hold(void){}
void Servo_Poll(void){}
bool Servo_Busy(ServoId id){return false;}
HAL_StatusTypeDef Servo_Move(ServoId id,uint16_t angle){
    servo++;
    if(id==SERVO_TRAY)trayMoves++;
    return HAL_OK;
}
HAL_StatusTypeDef ZDT_PollEncoder(uint8_t id,uint16_t *p){*p=phase[id];return HAL_OK;}
bool ZDT_MonitorPoll(bool allowCadReference, bool idle){
    if(tick%40==0){ArmEncoder_Poll(5);ArmEncoder_Poll(6);}
    if (pairWhenIdle && allowCadReference && tick % 40 == 0)
    {
        for (uint8_t id = ROBOT_X_ID; id <= ROBOT_Z_ID; ++id)
        {
            if (!Calibration_CadPending(id)) continue;
            assert(Calibration_PollCadReference(id, true) == HAL_BUSY);
            assert(Calibration_PollCadReference(id, false) == HAL_BUSY);
            assert(Calibration_PollCadReference(id, false) == HAL_OK);
        }
    }
    return false;
}
void ZDT_CancelRequest(void){}
ZDT_Feedback ZDT_GetFeedback(uint8_t a)
{
    uint8_t enabled = disabledAxes & (1u << a) ? 0 : ZDT_STATUS_ENABLED;
    return (ZDT_Feedback){true,true,enabled | ZDT_STATUS_AT_TARGET | motorStatus[a],tick};
}
static void FinishDrive(void)
{
    if (!drivePending || tick<driveReadyMs) return;
    for (int i = 1; i <= 4; ++i) {
        /* 现场偏差相对固件的整数目标计数，避免仿真四舍五入产生额外一计数。 */
        int64_t scaled = (int64_t)queued[i] * ZDT_POSITION_COUNTS_PER_REV;
        if (i == missedWheel)
            counts[i] += scaled / ZDT_PULSES_PER_REVOLUTION + endError;
        else
            counts[i] += lround((double)scaled / ZDT_PULSES_PER_REVOLUTION);
    }
    drivePending=false;
}
HAL_StatusTypeDef ZDT_PollFlags(uint8_t a,uint8_t *f)
{
    FinishDrive();
    *f=ZDT_GetFeedback(a).flags;
    if ((a<=4 && drivePending) || a==missedWheel) *f &= ~ZDT_STATUS_AT_TARGET;
    return HAL_OK;
}
HAL_StatusTypeDef ZDT_PollEnable(uint8_t id){
    disabledAxes &= ~(1u << id);
    ++enableCount;
    return HAL_OK;
}
HAL_StatusTypeDef ZDT_PollEnableState(uint8_t id,bool enabled){
    if(enabled){disabledAxes &= ~(1u << id);++enableCount;}
    else disabledAxes |= (1u << id);
    return HAL_OK;
}
HAL_StatusTypeDef ZDT_PollPosition(uint8_t a,int64_t *p){
    if (a==timeoutWheel && drivePending) return HAL_TIMEOUT;
    *p=counts[a];return HAL_OK;
}
HAL_StatusTypeDef ZDT_PollAbsolute(uint8_t a,int32_t p,uint16_t r,uint8_t acc){
    if(a==ROBOT_Z_ID)liftMoves++;
    counts[a]=lround(p*65536./3200);
    phase[a]=(uint16_t)(counts[a]+offsets[a]);
    return HAL_OK;
}
HAL_StatusTypeDef ZDT_PollJog(uint8_t a,uint8_t d,uint16_t n){
    assert(n<=256&&n>0);jog++;
    if(a==ROBOT_Z_ID)liftMoves++;
    if(!stale){
        int32_t delta=(d?-1:1)*lround(n*65536./3200);
        if(a==ROBOT_X_ID){delta+=xJogBias;xJogBias=0;}
        phase[a]+=delta;
        counts[a]+=delta;
    }
    return HAL_OK;
}
HAL_StatusTypeDef ZDT_PollQueue(uint8_t a,uint8_t d,uint16_t r,uint8_t acc,uint32_t n){
    assert(a>=1&&a<=4);wheelMoves++;queued[a]=d?-(int)n:(int)n;rpm=r;return HAL_OK;
}
HAL_StatusTypeDef ZDT_PollMoveRelative(uint8_t a,uint8_t d,uint16_t r,uint8_t acc,uint32_t n){
    assert(a>4 || !missedWheel);
    if (a == ROBOT_X_ID)
    {
        if (!xLimitMotion) return HAL_OK;
        int64_t delta = (d ? -1 : 1) * (int64_t)lround(n * 65536.0 / 3200.0);
        int64_t next = counts[a] + delta;
        if (d == ZDT_MOTOR_DIR_CW)
        {
            if (next > xInnerCounts) next = xInnerCounts;
        }
        else if (next < xOuterCounts) next = xOuterCounts;
        counts[a] = next;
        phase[a] = (uint16_t)(counts[a] + offsets[a]);
        return HAL_OK;
    }
    return ZDT_PollQueue(a,d,r,acc,n);
}
HAL_StatusTypeDef ZDT_PollClearStall(uint8_t a){
    if (a == ROBOT_X_ID) motorStatus[a] &= (uint8_t)~ZDT_STATUS_STALL_PROTECTION;
    return a>=1&&a<=ZDT_MOTOR_COUNT?HAL_OK:HAL_ERROR;
}
HAL_StatusTypeDef ZDT_PollSync(void){
    drivePending=true;
    FinishDrive();
    return HAL_OK;
}
HAL_StatusTypeDef ZDT_Stepper_Stop(uint8_t id){
    if (!id) drivePending=false;
    stops++;
    return HAL_OK;
}
HAL_StatusTypeDef ZDT_Stepper_ReadPosition(uint8_t a,int64_t *p){return ZDT_PollPosition(a,p);}
HAL_StatusTypeDef ZDT_Stepper_ReadFlags(uint8_t a,uint8_t *f){return ZDT_PollFlags(a,f);}
HAL_StatusTypeDef ZDT_Stepper_QueueRelative(uint8_t a,uint8_t d,uint16_t r,uint8_t acc,uint32_t n,bool b){return HAL_ERROR;}
HAL_StatusTypeDef ZDT_Stepper_Enable(uint8_t a,bool on){return HAL_ERROR;}
HAL_StatusTypeDef ZDT_Stepper_StartSynchronized(void){return HAL_ERROR;}
static void poll(int times){while(times--){tick+=5;Robot_Poll();}}
static void tap(unsigned key,int ticks){buttons=key;poll(ticks);buttons=0;poll(8);}
static void send(const char *s,int ticks){rx=s;tx[0]=0;poll(ticks);}
static void expect(const char *s){if(!strstr(tx,s)){fprintf(stderr,"missing %s in %s\n",s,tx);exit(1);}}
#define LOOK "{\"t\":\"actuate\",\"id\":11,\"mech\":5,\"name\":\"operator\",\"code\":55,\"params\":{\"x\":0,\"y\":0,\"z\":0.25}}\n"
#define FETCH "{\"t\":\"actuate\",\"id\":12,\"mech\":5,\"code\":51,\"params\":{\"x\":0.18,\"y\":-0.05,\"z\":0.06}}\n"
#define MOVE "{\"t\":\"actuate\",\"id\":13,\"mech\":5,\"code\":55,\"params\":{\"x\":0.18,\"y\":-0.05,\"z\":0.06}}\n"

static void CheckDriveEndpoint(void)
{
    const char *first="{\"t\":\"move\",\"id\":94,\"x\":1.05,\"y\":0.2318}\n";
    /* 2 区现场：左后轮比目标多走 1237、739、1030 计数后停住。 */
    driveReadyMs=tick+200;
    missedWheel=1;
    endError=1237;
    send(first,85);
    assert(!*tx && queued[1]==17179);
    poll(50);
    expect("\"kind\":\"move_done\",\"id\":94,\"ok\":true");
    expect("\"error_counts\":1237");
    endError=739;
    send(first,120);
    expect("\"ok\":true");
    expect("\"error_counts\":739");
    endError=1030;
    send(first,120);
    expect("\"ok\":true");
    expect("\"error_counts\":1030");

    /* 反向轮子和正常的下一段以新起点计算。 */
    missedWheel=4;
    endError=1536;
    send(first,120);
    expect("\"ok\":true");
    expect("\"wheel\":4");
    expect("\"error_counts\":-1536");
    missedWheel=0;
    send("{\"t\":\"move\",\"id\":95,\"x\":-0.0065,\"y\":0.8545}\n",120);
    expect("\"kind\":\"move_done\",\"id\":95,\"ok\":true");
    assert(!strstr(tx,"error_counts"));

    /* 短距离对位、大偏差、堵转和仍在运动时都不能按放宽后的容差通过。 */
    missedWheel=1;
    endError=1237;
    send("{\"t\":\"move\",\"id\":96,\"x\":0.01,\"y\":0}\n",180);
    assert(!*tx);
    send("{\"t\":\"stop\",\"id\":97}\n",2);
    send("{\"t\":\"turn\",\"id\":100,\"angle\":90,\"speed\":30}\n",180);
    assert(!*tx && abs(queued[1]) >= ZDT_PULSES_PER_REVOLUTION);
    send("{\"t\":\"stop\",\"id\":101}\n",2);
    endError=1537;
    send(first,180);
    expect("\"reason\":\"position_error\"");
    expect("\"wheel\":1");
    expect("\"error_counts\":1537");
    endError=1237;
    motorStatus[1]=ZDT_STATUS_STALL;
    send(first,180);
    assert(!*tx);
    send("{\"t\":\"stop\",\"id\":98}\n",2);
    motorStatus[1]=0;
    send(first,30);
    for (int i=0;i<12;++i) {
        counts[1]-=50;
        poll(10);
    }
    assert(!*tx);
    send("{\"t\":\"stop\",\"id\":99}\n",2);
    poll(100);
    assert(!strstr(tx,"move_done\",\"id\":94,\"ok\":true"));
    missedWheel=0;

    timeoutWheel=2;
    driveReadyMs=tick+200;
    send(first,40);
    expect("\"reason\":\"motor_timeout\"");
    expect("\"wheel\":2");
    expect("\"phase\":\"check_travel\"");
    assert(!drivePending);
    timeoutWheel=0;
}

static void CheckStart(void)
{
    send("{\"t\":\"stop\",\"id\":400}\n", 2);
    send("{\"t\":\"start\",\"id\":401,\"op\":\"poll\"}\n", 2);
    expect("\"kind\":\"start_done\"");
    expect("\"ok\":false");
    expect("\"reason\":\"not_armed\"");

    buttons = 1;
    send("{\"t\":\"start\",\"id\":402,\"op\":\"dual\"}\n", 2);
    expect("\"kind\":\"start_done\"");
    expect("\"ok\":true");
    expect("\"zone\":0,\"selected\":0");
    poll(10);
    send("{\"t\":\"start\",\"id\":403,\"op\":\"poll\"}\n", 2);
    expect("\"zone\":0,\"selected\":0");

    /* 待发但未发车前拒绝所有运动、机构和标定命令。 */
    unsigned armedStops=stops, armedWheels=wheelMoves, armedJog=jog;
    unsigned armedLift=liftMoves, armedServo=servo, armedYaw=yawWrites;
    send("{\"t\":\"move\",\"id\":420,\"x\":1,\"y\":0}\n", 2);
    expect("\"kind\":\"move_done\"");
    expect("\"ok\":false");
    expect("\"reason\":\"start_armed\"");
    send("{\"t\":\"turn\",\"id\":421,\"angle\":90,\"speed\":60}\n", 2);
    expect("\"kind\":\"turn_done\"");
    expect("\"ok\":false");
    expect("\"reason\":\"start_armed\"");
    send("{\"t\":\"motor\",\"id\":422,\"mech\":1,\"x\":1,\"y\":0,\"speed\":30}\n", 2);
    expect("\"kind\":\"motor_done\"");
    expect("\"ok\":false");
    expect("\"reason\":\"start_armed\"");
    send("{\"t\":\"calx\",\"id\":423,\"op\":\"status\"}\n", 2);
    expect("\"kind\":\"calx_done\"");
    expect("\"ok\":false");
    expect("\"reason\":\"start_armed\"");
    send(LOOK, 2);
    expect("\"kind\":\"actuate_done\"");
    expect("\"ok\":false");
    expect("\"reason\":\"start_armed\"");
    assert(stops==armedStops && wheelMoves==armedWheels && jog==armedJog &&
           liftMoves==armedLift && servo==armedServo && yawWrites==armedYaw);

    buttons = 0;
    poll(5);
    buttons = 1;
    poll(2);
    buttons = 0;
    poll(6);
    buttons = 1;
    poll(5);
    buttons = 0;
    poll(6);
    send("{\"t\":\"start\",\"id\":404,\"op\":\"poll\"}\n", 2);
    expect("\"zone\":1,\"selected\":0");
    buttons = 3;
    send("{\"t\":\"start\",\"id\":405,\"op\":\"dual\"}\n", 2);
    expect("\"ok\":true");
    buttons = 0;
    poll(6);
    buttons = 2;
    poll(5);
    buttons = 0;
    poll(6);
    send("{\"t\":\"start\",\"id\":406,\"op\":\"poll\"}\n", 2);
    expect("\"zone\":2,\"selected\":0");

    buttons = 0;
    send("{\"t\":\"start\",\"id\":407,\"op\":\"single\"}\n", 2);
    expect("\"zone\":0,\"selected\":1");
    poll(3);
    buttons = 1;
    poll(5);
    buttons = 0;
    poll(6);
    send("{\"t\":\"start\",\"id\":408,\"op\":\"poll\"}\n", 2);
    expect("\"zone\":0,\"selected\":2");
    uint8_t displayMode, displaySelected;
    Robot_StartFeedback(&displayMode, NULL, &displaySelected);
    assert(displayMode == 2 && displaySelected == 2);
    buttons = 3;
    poll(8);
    buttons = 0;
    poll(6);
    send("{\"t\":\"start\",\"id\":409,\"op\":\"poll\"}\n", 2);
    expect("\"zone\":0,\"selected\":2");
    buttons = 2;
    poll(5);
    buttons = 0;
    poll(6);
    send("{\"t\":\"start\",\"id\":410,\"op\":\"poll\"}\n", 2);
    expect("\"zone\":2,\"selected\":2");

    send("{\"t\":\"stop\",\"mech\":5}\n", 2);
    send("{\"t\":\"start\",\"id\":411,\"op\":\"poll\"}\n", 2);
    expect("\"ok\":true");
    expect("\"zone\":2,\"selected\":2");

    send("{\"t\":\"start\",\"id\":412,\"op\":\"dual\"}\n", 2);
    expect("\"zone\":0,\"selected\":0");
    buttons = 128;
    poll(2);
    expect("\"kind\":\"mcu_error\",\"ok\":false,\"data\":{\"reason\":\"key_stop\"");
    buttons = 0;
    send("{\"t\":\"start\",\"id\":413,\"op\":\"poll\"}\n", 2);
    expect("\"kind\":\"start_done\"");
    expect("\"ok\":false");
    expect("\"reason\":\"key_stop\"");
    send("{\"t\":\"move\",\"id\":414,\"x\":0.01,\"y\":0}\n", 2);
    expect("\"kind\":\"move_done\"");
    expect("\"ok\":false");
    expect("\"reason\":\"key_stop\"");
    send("{\"t\":\"stop\",\"id\":415}\n", 2);
    expect("\"kind\":\"stop_done\"");
    expect("\"ok\":true");
    assert(!Calibration_Active());
    send("{\"t\":\"start\",\"id\":416,\"op\":\"poll\"}\n", 2);
    expect("\"reason\":\"not_armed\"");

    send("{\"t\":\"start\",\"id\":417,\"op\":\"dual\"}\n", 2);
    poll(210);
    send("{\"t\":\"start\",\"id\":418,\"op\":\"poll\"}\n", 2);
    expect("\"reason\":\"not_armed\"");

    /* 等待按键期间达妙掉线：轮询报 busy，恢复时仍按住的键不能补触发。 */
    send("{\"t\":\"stop\",\"id\":430}\n", 2);
    send("{\"t\":\"start\",\"id\":431,\"op\":\"dual\"}\n", 2);
    expect("\"ok\":true");
    expect("\"zone\":0,\"selected\":0");
    poll(10);
    dm.online = false;
    send("{\"t\":\"start\",\"id\":432,\"op\":\"poll\"}\n", 2);
    expect("\"ok\":false");
    expect("\"reason\":\"busy\"");
    buttons = 1;
    poll(5);
    dm.online = true;
    poll(6);
    send("{\"t\":\"start\",\"id\":433,\"op\":\"poll\"}\n", 2);
    expect("\"ok\":true");
    expect("\"zone\":0,\"selected\":0");
    buttons = 0;
    poll(6);
    buttons = 1;
    poll(5);
    buttons = 0;
    poll(6);
    send("{\"t\":\"start\",\"id\":434,\"op\":\"poll\"}\n", 2);
    expect("\"zone\":1,\"selected\":0");

    /* 达妙总线故障同样拒绝待发，且必须完整松键后才能重新发车。 */
    send("{\"t\":\"stop\",\"id\":435}\n", 2);
    send("{\"t\":\"start\",\"id\":436,\"op\":\"dual\"}\n", 2);
    expect("\"zone\":0,\"selected\":0");
    poll(10);
    dm.busFault = true;
    send("{\"t\":\"start\",\"id\":437,\"op\":\"poll\"}\n", 2);
    expect("\"ok\":false");
    expect("\"reason\":\"busy\"");
    buttons = 1;
    poll(5);
    dm.busFault = false;
    poll(6);
    send("{\"t\":\"start\",\"id\":438,\"op\":\"poll\"}\n", 2);
    expect("\"ok\":true");
    expect("\"zone\":0,\"selected\":0");
    buttons = 0;
    poll(6);
    buttons = 2;
    poll(5);
    buttons = 0;
    poll(6);
    send("{\"t\":\"start\",\"id\":439,\"op\":\"poll\"}\n", 2);
    expect("\"zone\":2,\"selected\":0");
    send("{\"t\":\"stop\",\"id\":440}\n", 2);
    expect("\"kind\":\"stop_done\"");
    expect("\"ok\":true");
}
static void CheckLimits(void)
{
    int32_t position, pulses;
    /* 多圈展开：Z 31500..137819（软上限收到 157.5 mm），X 27955..112443。 */
    assert(ArmPhasePosition(ROBOT_Z_ID,65535,&position) && position==131071);
    assert(ArmPhasePosition(ROBOT_Z_ID,0,&position) && position==131072);
    assert(ArmPhasePosition(ROBOT_Z_ID,6747,&position) && position==137819);
    /* 顶圈上限相位 6747 之后的相位属于中间圈（高度 78~80 mm 段），不能误判越界。 */
    assert(ArmPhasePosition(ROBOT_Z_ID,6748,&position) && position==72284);
    assert(ArmPhasePosition(ROBOT_Z_ID,9600,&position) && position==75136);
    assert(ArmPhasePosition(ROBOT_Z_ID,9601,&position) && position==75137);
    assert(ArmPhasePosition(ROBOT_Z_ID,31499,&position) && position==97035);
    assert(ArmPhasePosition(ROBOT_X_ID,46137,&position) && position==111673);
    assert(ArmPhasePosition(ROBOT_X_ID,46908,&position) && position==46908);
    assert(ArmPhasePosition(ROBOT_X_ID,64202,&position) && position==64202);
    assert(!ArmPhaseTargetAllowed(ROBOT_Z_ID,6747));
    assert(ArmPhaseTargetAllowed(ROBOT_Z_ID,6748));
    assert(ArmPhaseTargetAllowed(ROBOT_Z_ID,9600));
    assert(ArmPhaseTargetAllowed(ROBOT_Z_ID,6000));
    assert(ArmRemainingPulses(ROBOT_Z_ID,ARM_Z_MAX_POS-ARM_LIMIT_MARGIN,ZDT_MOTOR_DIR_CW)==0);
    assert(ArmRemainingPulses(ROBOT_Z_ID,ARM_Z_MAX_POS-ARM_LIMIT_MARGIN,ZDT_MOTOR_DIR_CCW)>0);
    assert(ArmRemainingPulses(ROBOT_Z_ID,ARM_Z_MIN_POS+ARM_LIMIT_MARGIN,ZDT_MOTOR_DIR_CCW)==0);
    assert(ArmRemainingPulses(ROBOT_Z_ID,ARM_Z_MIN_POS+ARM_LIMIT_MARGIN,ZDT_MOTOR_DIR_CW)>0);
    assert(ArmRemainingPulses(ROBOT_X_ID,ARM_X_MAX_POS-ARM_LIMIT_MARGIN,ZDT_MOTOR_DIR_CW)==0);
    assert(ArmRemainingPulses(ROBOT_X_ID,ARM_X_MAX_POS-ARM_LIMIT_MARGIN,ZDT_MOTOR_DIR_CCW)>0);
    assert(ArmRemainingPulses(ROBOT_X_ID,ARM_X_MIN_POS+ARM_LIMIT_MARGIN,ZDT_MOTOR_DIR_CCW)==0);
    assert(ArmRemainingPulses(ROBOT_X_ID,ARM_X_MIN_POS+ARM_LIMIT_MARGIN,ZDT_MOTOR_DIR_CW)>0);
    /* 上电停靠允许落在软下限下方：X 用小余量，Z 断电会落到机械底限位。 */
    assert(ArmPositionAllowed(ROBOT_X_ID,ARM_X_MIN_POS-ARM_LIMIT_MARGIN,0));
    assert(!ArmPositionAllowed(ROBOT_X_ID,ARM_X_MIN_POS-ARM_LIMIT_MARGIN-1,0));
    assert(ArmPositionAllowed(ROBOT_Z_ID,ARM_Z_MIN_POS-ARM_Z_PARK_MARGIN,0));
    assert(!ArmPositionAllowed(ROBOT_Z_ID,ARM_Z_MIN_POS-ARM_Z_PARK_MARGIN-1,0));
    /* Z 上电配对按 0x36 零点选离底部最近的圈次，含机械底限位停靠。 */
    assert(ArmCadPosition(ROBOT_Z_ID,31457,7,&position) && position==31457);
    assert(ArmCadPosition(ROBOT_Z_ID,31738,288,&position) && position==31738);
    assert(ArmCadPosition(ROBOT_Z_ID,29545,-1905,&position) && position==29545);
    /* 驱动器重新上电后 0x36 零点变化，底限位停靠的圈次仍应选第一段。 */
    assert(ArmCadPosition(ROBOT_Z_ID,29553,-571,&position) && position==29553);
    assert(ArmCadPosition(ROBOT_Z_ID,62585,96671,&position) && position==128121);
    assert(ArmCadPosition(ROBOT_Z_ID,6747,106150,&position) && position==137819);
    assert(!ArmCadPosition(ROBOT_Z_ID,9600,109222,&position));
    /* 底限位相位偏高（实测到 35697）仍应配对；超过新容差 5120 才拒绝。 */
    assert(ArmCadPosition(ROBOT_Z_ID,35604,0,&position) && position==35604);
    assert(ArmCadPosition(ROBOT_Z_ID,36620,0,&position) && position==36620);
    assert(!ArmCadPosition(ROBOT_Z_ID,36621,0,&position));
    /* 抬高姿态且 0x36 计数被清零时，同相位的 80 mm 低圈次远离底部，拒绝配对。 */
    assert(!ArmCadPosition(ROBOT_Z_ID,8217,0,&position));
    assert(!ArmCadPosition(ROBOT_Z_ID,8000,0,&position));
    ArmEncoder_SetReference(ROBOT_Z_ID,31450);
    assert(ArmEncoder_ReferenceMatches(ROBOT_Z_ID,-1905,29545));
    assert(!ArmEncoder_Pulses(ROBOT_Z_ID,0,&pulses));
    ArmEncoder_SetReference(ROBOT_Z_ID,64000);
    assert(ArmEncoder_ReferenceMatches(ROBOT_Z_ID,1536,65536));
    assert(!ArmEncoder_ReferenceMatches(ROBOT_Z_ID,0,65536));
    assert(ArmEncoder_Pulses(ROBOT_Z_ID,1536,&pulses) && pulses==75);
    assert(!ArmEncoder_Pulses(ROBOT_Z_ID,76161,&pulses));
    assert(!ArmEncoder_Pulses(ROBOT_Z_ID,-31989,&pulses));
    ArmEncoder_ClearReference(ROBOT_Z_ID);
}

static void CheckManualJog(void)
{
    send("{\"t\":\"stop\",\"id\":50}\n",1);
    lift.minMm=reach.minMm=NAN;
    tap(128,9); /* K8 */
    phase[ROBOT_Z_ID]=65500;
    counts[ROBOT_Z_ID]=8000;
    unsigned before=jog;
    tap(1,52); /* K1 上升跨零 */
    assert(jog>before && phase[ROBOT_Z_ID]<ARM_Z_TOP_PHASE);
    assert(Calibration_View()->page==CAL_LOW);
    /* 绑定多圈基准后，上行靠近上限余量只剩 19 计数，不能再点动。 */
    ArmEncoder_SetReference(ROBOT_Z_ID, 0);
    phase[ROBOT_Z_ID]=(ARM_Z_MAX_POS-65536*2)-ARM_LIMIT_MARGIN-19;
    counts[ROBOT_Z_ID]=(int64_t)ZDT_POSITION_COUNTS_PER_REV*2+phase[ROBOT_Z_ID];
    before=jog;
    tap(1,52);
    assert(jog==before);
    tap(2,52); /* K2 允许退回 */
    assert(jog>before && Calibration_View()->page==CAL_LOW);
    ArmEncoder_SetReference(ROBOT_X_ID, 0);
    phase[ROBOT_X_ID]=ARM_X_EXTEND_PHASE+ARM_LIMIT_MARGIN+19;
    counts[ROBOT_X_ID]=phase[ROBOT_X_ID];
    before=jog;
    tap(4,52); /* K3 继续伸出会越过余量 */
    assert(jog==before);
    tap(8,52); /* K4 允许收回 */
    assert(jog>before && Calibration_View()->page==CAL_LOW);
    ArmEncoder_ClearReference(ROBOT_Z_ID);
    ArmEncoder_ClearReference(ROBOT_X_ID);
    tap(128,9);tap(128,9);
    assert(!Calibration_Active());
}

static void CheckReferenceCapture(void)
{
    lift.minMm=45;
    lift.maxMm=90;
    phase[ROBOT_Z_ID]=32500;
    counts[ROBOT_Z_ID]=-1234;
    tap(128,9);tap(1,9);tap(64,9);
    assert(Calibration_View()->page==CAL_REFERENCE);
    tap(64,9);poll(55);
    assert(Calibration_View()->page==CAL_DONE);
    assert(ArmEncoder_ReferenceMatches(ROBOT_Z_ID,-1234,32500));
}

static void CheckCadReferences(void)
{
    unsigned sentJog=jog, sentServo=servo;
    tap(128,9); /* 从上次标定结果返回选轴 */
    phase[ROBOT_X_ID]=50100;
    counts[ROBOT_X_ID]=-5421;
    tap(4,9);tap(16,9);
    assert(Calibration_View()->page==CAL_CAD_REFERENCE);
    tap(64,9);poll(55);
    assert(Calibration_View()->page==CAL_DONE);
    assert(ArmEncoder_ReferenceMatches(ROBOT_X_ID,-5421,50100));
    assert(fabsf(reach.minMm-175.3754f)<.01f && fabsf(reach.maxMm-331.2650f)<.01f);
    float atDrop=Kin_AxisMm((KinScale){reach.mmPerRev,reach.zeroMm},
                           counts[ROBOT_X_ID]+(ARM_DROP_X_POS-50100),ZDT_POSITION_COUNTS_PER_REV);
    assert(fabsf(ArmMeasuredCoordinate(ROBOT_X_ID,atDrop)-190.9376f)<.01f);

    tap(128,9);
    phase[ROBOT_Z_ID]=1000;
    counts[ROBOT_Z_ID]=32019;
    tap(1,9);tap(32,9);
    assert(Calibration_View()->page==CAL_CAD_REFERENCE);
    tap(64,9);poll(55);
    assert(Calibration_View()->page==CAL_DONE);
    assert(ArmEncoder_ReferenceMatches(ROBOT_Z_ID,32019,66536));
    assert(fabsf(lift.minMm-28.3387f)<.01f && fabsf(lift.maxMm-156.8734f)<.01f);
    assert(jog==sentJog && servo==sentServo);
#ifndef TEST_GEOMETRY
    assert(Operator_Calibrated());
#endif
}

static void CheckJogStallFlags(void)
{
    phase[ROBOT_Z_ID]=50000;
    motorStatus[ROBOT_Z_ID]=ZDT_STATUS_STALL;
    tap(128,9);
    unsigned sent=jog, stopped=stops;
    buttons=1;
    poll(86);
    assert(Calibration_View()->moving && jog>=sent+2 && stops==stopped);
    motorStatus[ROBOT_Z_ID]|=ZDT_STATUS_STALL_PROTECTION;
    sent=jog;
    poll(8);
    assert(!Calibration_View()->moving && jog==sent && stops==stopped+1);
    assert(Calibration_View()->page==CAL_FAULT && Calibration_View()->faultCommand==0x3a);
    buttons=0;
    motorStatus[ROBOT_Z_ID]=0;
    poll(8);
    tap(128,9);tap(128,9);
    assert(!Calibration_Active());
}

static void CheckPlanarArm(void)
{
    phase[ROBOT_X_ID]=50000;
    phase[ROBOT_Z_ID]=51000;
    dm.positionRad=101.9f/57.29577951f;
    dm.state=1;
    poll(12);
    unsigned savedLift=liftMoves, savedWheels=wheelMoves, savedTray=trayMoves;
    unsigned savedJog=jog, savedServo=servo;
    send("{\"t\":\"ping\",\"id\":71}\n",2);
    expect("\"plane\":{\"x\":50000,\"z\":51000,\"yaw_mdeg\":");
    send("{\"t\":\"actuate\",\"id\":72,\"mech\":5,\"code\":57,\"params\":{\"x\":50100,\"y\":101.9,\"z\":51000}}\n",4);
    expect("arm_not_stationary");
    send("{\"t\":\"actuate\",\"id\":73,\"mech\":5,\"code\":56,\"params\":{\"x\":50600,\"y\":103.5,\"z\":51100}}\n",4);
    expect("z_hold_mismatch");
    send("{\"t\":\"actuate\",\"id\":74,\"mech\":5,\"code\":56,\"params\":{\"x\":53000,\"y\":103.5,\"z\":51000}}\n",4);
    expect("plane_step_range");
    assert(jog==savedJog && servo==savedServo);
    send("{\"t\":\"actuate\",\"id\":75,\"mech\":5,\"code\":56,\"params\":{\"x\":50600,\"y\":103.5,\"z\":51000}}\n",140);
    expect("plane_aligned");
    assert(jog>savedJog && abs((int)phase[ROBOT_X_ID]-50600)<=ARM_POINT_TOL);
    assert(fabsf(dm.positionRad*57.29577951f-103.5f)<.1f && servo==savedServo);
    unsigned beforeOffline=stops;
    poll(220);
    assert(!displayedHostOnline && Operator_Holding() && stops==beforeOffline);
    savedJog=jog;
    send("{\"t\":\"actuate\",\"id\":76,\"mech\":5,\"code\":57,\"params\":{\"x\":50600,\"y\":103.5,\"z\":51000}}\n",20);
    expect("gripper_open");
    assert(servo==savedServo+1 && jog==savedJog && liftMoves==savedLift &&
           wheelMoves==savedWheels && trayMoves==savedTray && phase[ROBOT_Z_ID]==51000);
    send("{\"t\":\"stop\",\"id\":77,\"mech\":5}\n",3);
    expect("stop_done");
    phase[ROBOT_X_ID]=40285;
    phase[ROBOT_Z_ID]=35085;
    dm.positionRad=101.9f/57.29577951f;
    poll(12);
    savedServo=servo;
    savedJog=jog;
    unsigned savedStops=stops;
    send("{\"t\":\"ping\",\"id\":78}\n",2);
    expect("\"plane\":{\"x\":40285,\"z\":35085,\"yaw_mdeg\":");
    expect("\"plane_error\":\"\"");
    expect("\"dm_online\":true");
    expect("\"dm_state\":");
    expect("\"dm_bus_fault\":false");
    send("{\"t\":\"actuate\",\"id\":79,\"mech\":5,\"code\":56,\"params\":{\"x\":46500,\"y\":101.9,\"z\":35085}}\n",4);
    expect("plane_out_of_range");
    send("{\"t\":\"actuate\",\"id\":80,\"mech\":5,\"code\":57,\"params\":{\"x\":40285,\"y\":101.9,\"z\":35085}}\n",20);
    expect("gripper_open");
    expect("\"holding\":false");
    assert(servo==savedServo+1 && jog==savedJog && stops==savedStops &&
           liftMoves==savedLift && wheelMoves==savedWheels && trayMoves==savedTray &&
           phase[ROBOT_X_ID]==40285 && phase[ROBOT_Z_ID]==35085);

    /* 58 原位夹紧与 57 张爪对称：只在静止且姿态一致时动夹爪舵机。 */
    savedServo=servo;
    savedJog=jog;
    send("{\"t\":\"actuate\",\"id\":134,\"mech\":5,\"code\":58,\"params\":{\"x\":40485,\"y\":101.9,\"z\":35085}}\n",4);
    expect("arm_not_stationary");
    assert(servo==savedServo && jog==savedJog);
    send("{\"t\":\"actuate\",\"id\":135,\"mech\":5,\"code\":58,\"params\":{\"x\":40285,\"y\":101.9,\"z\":35085}}\n",20);
    expect("gripper_close");
    expect("\"holding\":false");
    assert(servo==savedServo+1 && jog==savedJog && stops==savedStops &&
           liftMoves==savedLift && wheelMoves==savedWheels && trayMoves==savedTray &&
           phase[ROBOT_X_ID]==40285 && phase[ROBOT_Z_ID]==35085);
    send("{\"t\":\"stop\",\"id\":136,\"mech\":5}\n",3);
    expect("stop_done");

    /* 实机从 64165 指向 63550，曾因到达 63519 时超过脉冲预计点而误停。 */
    phase[ROBOT_X_ID]=64165;
    xJogBias=-73;
    poll(12);
    send("{\"t\":\"actuate\",\"id\":81,\"mech\":5,\"code\":56,\"params\":{\"x\":63550,\"y\":101.9,\"z\":35085}}\n",140);
    expect("plane_aligned");
    assert(phase[ROBOT_X_ID]==63519 && phase[ROBOT_Z_ID]==35085);
    savedJog=jog;
    savedStops=stops;
    xJogBias=-200;
    send("{\"t\":\"actuate\",\"id\":82,\"mech\":5,\"code\":56,\"params\":{\"x\":63000,\"y\":101.9,\"z\":35085}}\n",140);
    expect("plane_aligned");
    assert(jog==savedJog+2 && stops==savedStops &&
           abs((int)phase[ROBOT_X_ID]-63000)<=ARM_POINT_TOL);
    assert(phase[ROBOT_Z_ID]==35085 && wheelMoves==savedWheels && trayMoves==savedTray);
    savedJog=jog;
    stale=true;
    send("{\"t\":\"actuate\",\"id\":83,\"mech\":5,\"code\":56,\"params\":{\"x\":62500,\"y\":101.9,\"z\":35085}}\n",70);
    assert(jog==savedJog+1 && !*tx);
    send("{\"t\":\"stop\",\"id\":84,\"mech\":5}\n",2);
    expect("stop_done");
    stale=false;
    xJogBias=0;
}

static void CheckLongJog(void)
{
    send("{\"t\":\"stop\",\"id\":83}\n",2);
    lift.minMm=NAN;
    phase[ROBOT_Z_ID]=45000;
    tap(128,9);
    unsigned beforeJog=jog, beforeStop=stops;
    buttons=1;
    stale=true;
    poll(1200);
    /* 无到位反馈就等候；超过五秒也不额外停机或重发点动。 */
    assert(Calibration_View()->moving && jog==beforeJog+1 && stops==beforeStop);
    buttons=0;
    poll(8);
    stale=false;
    assert(!Calibration_View()->moving && stops==beforeStop+1);
    tap(128,9);tap(128,9);
}

#ifndef TEST_GEOMETRY
static void CheckLookWithoutTeaching(void)
{
    assert(!Calibration_Active());
    savedAxes = true;
    Calibration_Init();
    savedAxes = false;
    pairWhenIdle = true;
    disabledAxes = (1u << ROBOT_X_ID) | (1u << ROBOT_Z_ID);
    unsigned enables = enableCount;
    dm.state=1;
    dm.positionRad=89.122f/57.29577951f;
    phase[ROBOT_X_ID]=63519;
    phase[ROBOT_Z_ID]=35083;
    offsets[ROBOT_X_ID] = 63000;
    offsets[ROBOT_Z_ID] = 33300;
    counts[ROBOT_X_ID] = 519;
    counts[ROBOT_Z_ID] = 1783;
    poll(12);
    unsigned beforeServo=servo, beforeLift=liftMoves;
    send("{\"t\":\"ping\",\"id\":87}\n",1);
    expect("\"look_confirmed\":false");
    assert(enableCount == enables);
    send(LOOK,100);
    expect("\"stage\":\"look\"");
    expect("\"ok\":true");
    assert(enableCount == enables + 2 && Operator_Calibrated());
    assert(abs((int)phase[ROBOT_X_ID] - ARM_LOOK_X_PHASE) <= ARM_POINT_TOL);
    assert(abs((int)phase[ROBOT_Z_ID] - ARM_LOOK_Z_PHASE) <= ARM_POINT_TOL);
    assert(fabsf(dm.positionRad * 57.29577951f - ARM_LOOK_YAW_DEG) <= ARM_YAW_TOL_DEG);
    assert(Operator_LookReady() && Operator_Holding());
    pairWhenIdle = false;
    unsigned beforeJog=jog, beforeLookLift=liftMoves;
    uint16_t beforeX=phase[ROBOT_X_ID], beforeZ=phase[ROBOT_Z_ID];
    for (int i=0;i<3;i++){
        send(LOOK,2);expect("\"stage\":\"look\"");expect("\"holding\":true");
        assert(Operator_LookReady() && Operator_Holding());
    }
    /* 已在拍照位时不再移动；holding 期间 Operator_Service 会按 10 ms 刷新达妙目标。 */
    assert(jog==beforeJog && servo==beforeServo && liftMoves==beforeLookLift);
    assert(phase[ROBOT_X_ID]==beforeX && phase[ROBOT_Z_ID]==beforeZ);
    send("{\"t\":\"actuate\",\"id\":88,\"mech\":5,\"code\":55,\"params\":{\"x\":0.19,\"y\":0,\"z\":0.155}}\n",160);
    expect("\"stage\":\"moved\"");
    assert(!Operator_LookReady());
    send("{\"t\":\"stop\",\"mech\":5}\n",2);
    send(LOOK,160);
    expect("\"stage\":\"look\"");
    expect("\"ok\":true");
    assert(Operator_LookReady() && Operator_Holding());
    assert(abs((int)phase[ROBOT_X_ID] - ARM_LOOK_X_PHASE) <= ARM_POINT_TOL);
    assert(abs((int)phase[ROBOT_Z_ID] - ARM_LOOK_Z_PHASE) <= ARM_POINT_TOL);
    assert(fabsf(dm.positionRad * 57.29577951f - ARM_LOOK_YAW_DEG) <= ARM_YAW_TOL_DEG);
    assert(servo == beforeServo && liftMoves > beforeLift);
    send("{\"t\":\"stop\",\"mech\":5}\n",2);
    dm.positionRad -= 6.283185307f;
    poll(12);
    unsigned parkedYaw = yawWrites;
    /* stop 会松开达妙；已在拍照位时 look 也要重新使能并锁住拍照角，再调用直接通过。 */
    send(LOOK,160);expect("\"ok\":true");
    assert(yawWrites > parkedYaw && Operator_Holding());
    unsigned heldJog = jog, heldLift = liftMoves;
    send(LOOK,2);expect("\"ok\":true");
    assert(jog == heldJog && liftMoves == heldLift && Operator_Holding());
    send("{\"t\":\"stop\",\"mech\":5}\n",2);
    dm.positionRad += 0.2f;
    send(LOOK,2);
    assert(!*tx);
    send("{\"t\":\"stop\",\"id\":92,\"mech\":5}\n",2);
    expect("\"reason\":\"stopped\"");
    assert(!Operator_LookReady() && !Operator_WaitingForLook());
    send(LOOK,160);expect("\"ok\":true");
    assert(Operator_LookReady());
    send("{\"t\":\"stop\",\"id\":85}\n",2);
    tap(128,9);tap(1,9);
    assert(Calibration_View()->candidate.minMm == 18);
    tap(128,9);tap(128,9);
    dm.angleValid=false;
    send(LOOK,260);expect("yaw_feedback");
    dm.angleValid=true;
}
#endif

#ifdef TEST_GEOMETRY
static void CheckRingRoundTrip(void)
{
    static const float targets[][2] = {{.177f,.030f},{.180f,.000f},{.177f,-.030f}};
    lift.mmPerRev=160;lift.zeroMm=0;lift.minMm=4;lift.maxMm=90;
    reach.mmPerRev=-240;reach.zeroMm=130;reach.minMm=128;reach.maxMm=190;
    offsets[ROBOT_X_ID]=63000;
    offsets[ROBOT_Z_ID]=33300;
    for (uint8_t id=5;id<=6;++id){
        phase[id]=50000;
        counts[id]=(int32_t)phase[id]-offsets[id];
        ArmEncoder_SetReference(id,offsets[id]);
    }
    dm.positionRad=-3.14159265f;
    dm.state=1;
    poll(12);
    unsigned savedWheels=wheelMoves;
    for (int pass=0;pass<2;++pass){
        for (unsigned slot=0;slot<3;++slot){
            char command[150], expected[28];
            snprintf(command,sizeof(command),
                     "{\"t\":\"actuate\",\"id\":%u,\"mech\":5,\"code\":%u,"
                     "\"params\":{\"x\":%.3f,\"y\":%.3f,\"z\":0}}\n",
                     90u+3u*pass+slot,pass?52u:53u,targets[slot][0],targets[slot][1]);
            send(command,250);
            expect(pass?"\"stage\":\"placed\"":"\"stage\":\"loaded\"");
            snprintf(expected,sizeof(expected),"\"slot\":%u",slot);
            expect(expected);
            snprintf(expected,sizeof(expected),"\"count\":%u",pass?2u-slot:slot+1u);
            expect(expected);
        }
    }
    assert(wheelMoves==savedWheels);
}
#endif

#ifndef TEST_GEOMETRY
static void CheckAutoCadTransfer(void)
{
    /* 实车 X 轴有 Flash 实测限位，Z 轴仍按 CAD 基准上电配对。 */
    savedLimitX = true;
    savedLimitAxis = (ArmAxis){ROBOT_X_ID, -124.46253967285156f, NAN, 120.5f, 280.0f, 60};
    Calibration_Init();
    phase[ROBOT_X_ID] = 63247;
    offsets[ROBOT_X_ID] = 63000;
    counts[ROBOT_X_ID] = 247;
    phase[ROBOT_Z_ID] = 5727;
    offsets[ROBOT_Z_ID] = 33300;
    counts[ROBOT_Z_ID] = 37963;
    dm.positionRad = 0;
    dm.state = 1;
    assert(ArmEncoder_Poll(ROBOT_X_ID) == HAL_OK);
    assert(ArmEncoder_Poll(ROBOT_Z_ID) == HAL_OK);
    assert(!Calibration_CadPending(ROBOT_X_ID));
    assert(Calibration_AlignSavedXLimit(counts[ROBOT_X_ID], phase[ROBOT_X_ID]));
    assert(ArmEncoder_ReferenceMatches(ROBOT_X_ID, counts[ROBOT_X_ID], phase[ROBOT_X_ID]));
    assert(Calibration_CadPending(ROBOT_Z_ID));
    assert(Calibration_PollCadReference(ROBOT_Z_ID, true) == HAL_BUSY);
    assert(Calibration_PollCadReference(ROBOT_Z_ID, false) == HAL_BUSY);
    assert(Calibration_PollCadReference(ROBOT_Z_ID, false) == HAL_OK);
    assert(!Calibration_CadPending(ROBOT_Z_ID));
    assert(ArmEncoder_ReferenceMatches(ROBOT_Z_ID, counts[ROBOT_Z_ID], 71263));
    assert(Operator_Calibrated());
    unsigned before = liftMoves;
    send("{\"t\":\"actuate\",\"id\":110,\"mech\":5,\"code\":53,\"params\":{\"x\":-0.5,\"y\":0,\"z\":0.115}}\n",2);
    expect("target_out_of_range");
    assert(liftMoves == before);
    send("{\"t\":\"actuate\",\"id\":111,\"mech\":5,\"code\":53,\"params\":{\"x\":0.0,\"y\":-0.19,\"z\":0.115}}\n",250);
    expect("\"stage\":\"loaded\"");
    send("{\"t\":\"stop\",\"mech\":5}\n",2);
    /* 已完成的交接不触发 deck_reconcile；重复同一请求 id 才要求核对。 */
    send("{\"t\":\"ping\",\"id\":117}\n",1);
    expect("\"reconcile\":false");
    expect("\"count\":1");
    expect("\"last_id\":111");
    send("{\"t\":\"start\",\"id\":118,\"op\":\"dual\"}\n",2);
    expect("\"kind\":\"start_done\"");
    expect("\"ok\":false");
    expect("\"reason\":\"deck_not_empty\"");
    send("{\"t\":\"actuate\",\"id\":111,\"mech\":5,\"code\":53,\"params\":{\"x\":0.0,\"y\":-0.19,\"z\":0.115}}\n",2);
    expect("deck_reconcile");
    send("{\"t\":\"ping\",\"id\":118}\n",1);
    expect("\"reconcile\":true");
    send("{\"t\":\"start\",\"id\":119,\"op\":\"single\"}\n",2);
    expect("\"kind\":\"start_done\"");
    expect("\"ok\":false");
    expect("\"reason\":\"reconcile\"");
    send("{\"t\":\"stop\",\"id\":119,\"mech\":5,\"ack_last_id\":110}\n",2);
    expect("deck_ack_mismatch");
    send("{\"t\":\"stop\",\"id\":120,\"mech\":5,\"ack_last_id\":111}\n",2);
    expect("\"ok\":true");
    send("{\"t\":\"ping\",\"id\":121}\n",1);
    expect("\"reconcile\":false");
    send("{\"t\":\"actuate\",\"id\":112,\"mech\":5,\"code\":52,\"params\":{\"x\":0.0,\"y\":-0.19,\"z\":0.115}}\n",250);
    expect("\"stage\":\"placed\"");
    unsigned afterPlace = servo;
    send("{\"t\":\"ping\",\"id\":122}\n",1);
    expect("\"count\":0");
    expect("\"last_id\":112");
    send("{\"t\":\"actuate\",\"id\":112,\"mech\":5,\"code\":52,\"params\":{\"x\":0.0,\"y\":-0.19,\"z\":0.115}}\n",2);
    expect("deck_reconcile");
    assert(servo == afterPlace);
}

static void CheckYawSafeZone(void)
{
    send("{\"t\":\"stop\",\"id\":130,\"mech\":5,\"ack_last_id\":112}\n",2);
    expect("\"ok\":true");
    dm.state = 1;
    dm.positionRad = 90.0f / 57.29577951f;
    poll(12);
    unsigned beforeLift = liftMoves;
    /* 目标朝向反馈角 357.4° 落在元件区，必须直接拒绝且不启动运动。 */
    send("{\"t\":\"actuate\",\"id\":131,\"mech\":5,\"code\":55,"
         "\"params\":{\"x\":-0.19,\"y\":0.0,\"z\":0.155}}\n",4);
    expect("target_out_of_range");
    assert(liftMoves == beforeLift);
    /* 蓝环（反馈约 50°）转示教料盘点（反馈约 244.9°）不能经 0° 穿过元件区，
     * 应选正向 +194.9° 的等效分支而不是 -165.1°。 */
    send("{\"t\":\"actuate\",\"id\":132,\"mech\":5,\"code\":53,"
         "\"params\":{\"x\":-0.1405,\"y\":-0.1906,\"z\":0.0}}\n",260);
    expect("\"stage\":\"loaded\"");
    assert(fabsf(dm.positionRad * 57.29577951f - 244.855f) < 0.5f);
    send("{\"t\":\"stop\",\"id\":133,\"mech\":5}\n",2);
}

static void CheckDeckRegistration(void)
{
    /* 人工装料登记：校验 head/count 范围与类型，并同步到 ping 回包。 */
    send("{\"t\":\"deck\",\"id\":140,\"mech\":5,\"head\":3,\"count\":1}\n",2);
    expect("\"kind\":\"deck_done\"");
    expect("\"ok\":false");
    expect("\"reason\":\"invalid_head\"");
    send("{\"t\":\"deck\",\"id\":141,\"mech\":5,\"head\":0,\"count\":4}\n",2);
    expect("\"reason\":\"invalid_count\"");
    send("{\"t\":\"deck\",\"id\":142,\"mech\":5,\"head\":0,\"count\":1.5}\n",2);
    expect("\"reason\":\"invalid_request\"");
    send("{\"t\":\"deck\",\"id\":143,\"mech\":5}\n",2);
    expect("\"reason\":\"invalid_request\"");
    send("{\"t\":\"deck\",\"id\":144,\"mech\":5,\"head\":1,\"count\":2}\n",2);
    expect("\"kind\":\"deck_done\"");
    expect("\"ok\":true");
    expect("\"count\":2");
    expect("\"head\":1");
    send("{\"t\":\"ping\",\"id\":145}\n",1);
    expect("\"count\":2");
    expect("\"head\":1");
    /* 只改 head 时保留 count；只改 count 时保留 head。 */
    send("{\"t\":\"deck\",\"id\":146,\"mech\":5,\"head\":0}\n",2);
    expect("\"count\":2");
    expect("\"head\":0");
    send("{\"t\":\"deck\",\"id\":147,\"mech\":5,\"count\":0}\n",2);
    expect("\"count\":0");
    expect("\"head\":0");
}
#endif

static void CheckXLimitCalibration(void)
{
    int32_t position;
    savedAxes = false;
    savedLimitX = false;
    pairWhenIdle = false;
    disabledAxes = (1u << ROBOT_X_ID);
    motorStatus[ROBOT_X_ID] = 0;
    offsets[ROBOT_X_ID] = 10000;
    counts[ROBOT_X_ID] = 35000;
    phase[ROBOT_X_ID] = (uint16_t)(counts[ROBOT_X_ID] + offsets[ROBOT_X_ID]);
    xInnerCounts = 45000;
    xOuterCounts = 25000;
    xLimitMotion = true;
    Calibration_Init();

    send("{\"t\":\"calx\",\"id\":299,\"op\":\"status\"}\n", 2);
    expect("\"op\":\"status\"");
    expect("\"has_saved\":false");
    expect("\"min_mm\":null");

    /* 上电先用内端回零，再输入两端实测半径并保存。
     * 0x31 相位与逻辑坐标相差 offsets，不再假设与旧相位常量一致。 */
    send("{\"t\":\"calx\",\"id\":300,\"op\":\"home_in\"}\n", 1);
    poll(1000);
    expect("\"kind\":\"calx_done\"");
    expect("\"op\":\"home_in\"");
    expect("\"counts\":45000");
    expect("\"phase\":55000");
    expect("\"aligned\":false");
    assert(!ArmLimit_Active());

    float rIn = 180.0f;
    float b = GEO_TIP_SIDE_MM;
    float sIn = sqrtf(rIn * rIn - b * b);
    float sOut = sIn + (float)(xOuterCounts - xInnerCounts) * GEO_X_MM_PER_REV / 65536.0f;
    float rOut = sqrtf(sOut * sOut + b * b);
    char command[192];
    snprintf(command, sizeof(command),
             "{\"t\":\"calx\",\"id\":301,\"op\":\"set_in\",\"mm\":%.4f}\n", (double)rIn);
    send(command, 2);
    expect("\"op\":\"set_in\"");
    expect("\"ok\":true");

    send("{\"t\":\"calx\",\"id\":302,\"op\":\"home_out\"}\n", 1);
    poll(1500);
    expect("\"kind\":\"calx_done\"");
    expect("\"op\":\"home_out\"");
    expect("\"counts\":25000");
    expect("\"phase\":35000");

    snprintf(command, sizeof(command),
             "{\"t\":\"calx\",\"id\":303,\"op\":\"set_out\",\"mm\":%.4f}\n", (double)rOut);
    send(command, 2);
    expect("\"op\":\"set_out\"");
    expect("\"ok\":true");
    expect("\"min_mm\":180");
    assert(fabsf(reach.mmPerRev - GEO_X_MM_PER_REV) < 0.05f);
    assert(fabsf(reach.minMm - rIn) < 0.01f);
    assert(fabsf(reach.maxMm - rOut) < 0.01f);
    assert(Calibration_XLimitSaved());
    assert(ArmEncoder_HasReference(ROBOT_X_ID));
    assert(ArmEncoder_ReferenceMatches(ROBOT_X_ID, 25000, 35000));
    assert(ArmPhasePosition(ROBOT_X_ID, ArmXRawPhase(ARM_LOOK_X_PHASE), &position) &&
           position == ARM_LOOK_X_POS);

    /* 模拟重启：Flash 限位标定优先，X 不再走 CAD 自动配对；内端回零自动对齐。 */
    counts[ROBOT_X_ID] = 35000;
    phase[ROBOT_X_ID] = (uint16_t)(counts[ROBOT_X_ID] + offsets[ROBOT_X_ID]);
    Calibration_Init();
    assert(Calibration_XLimitSaved());
    assert(!Calibration_CadPending(ROBOT_X_ID));
    assert(!ArmEncoder_HasReference(ROBOT_X_ID));
    send("{\"t\":\"calx\",\"id\":304,\"op\":\"home_in\"}\n", 1);
    poll(1000);
    expect("\"op\":\"home_in\"");
    expect("\"counts\":45000");
    expect("\"aligned\":true");
    assert(ArmEncoder_HasReference(ROBOT_X_ID));
    assert(fabsf(reach.minMm - rIn) < 0.01f);
    assert(fabsf(reach.maxMm - rOut) < 0.01f);

    /* 模拟重新安装齿轮：0x31 绝对相位整体改变，仍能按内端硬限位对齐。 */
    offsets[ROBOT_X_ID] = 22345;
    counts[ROBOT_X_ID] = 35000;
    phase[ROBOT_X_ID] = (uint16_t)(counts[ROBOT_X_ID] + offsets[ROBOT_X_ID]);
    Calibration_Init();
    send("{\"t\":\"calx\",\"id\":308,\"op\":\"home_in\"}\n", 1);
    poll(1000);
    expect("\"op\":\"home_in\"");
    expect("\"counts\":45000");
    expect("\"aligned\":true");
    assert(ArmEncoder_ReferenceMatches(ROBOT_X_ID, 45000,
                                       (uint16_t)(45000 + offsets[ROBOT_X_ID])));
    assert(ArmPhasePosition(ROBOT_X_ID, ArmXRawPhase(ARM_LOOK_X_PHASE), &position) &&
           position == ARM_LOOK_X_POS);
    offsets[ROBOT_X_ID] = 10000;

    /* 归零中途 stop 必须中止并回报失败。 */
    counts[ROBOT_X_ID] = 35000;
    phase[ROBOT_X_ID] = (uint16_t)(counts[ROBOT_X_ID] + offsets[ROBOT_X_ID]);
    send("{\"t\":\"calx\",\"id\":305,\"op\":\"home_in\"}\n", 1);
    send("{\"t\":\"stop\",\"id\":306}\n", 2);
    expect("\"kind\":\"calx_done\"");
    expect("\"ok\":false");
    expect("stopped");
    assert(!ArmLimit_Active());

    /* 归零中途驱动报堵转保护：停止并带 stalled 标记，由上位机确认硬限位。 */
    counts[ROBOT_X_ID] = 35000;
    phase[ROBOT_X_ID] = 35000;
    motorStatus[ROBOT_X_ID] = 0;
    send("{\"t\":\"calx\",\"id\":307,\"op\":\"home_in\"}\n", 1);
    poll(2);
    motorStatus[ROBOT_X_ID] |= ZDT_STATUS_STALL_PROTECTION;
    poll(120);
    expect("\"kind\":\"calx_done\"");
    expect("\"op\":\"home_in\"");
    expect("\"ok\":true");
    expect("\"stalled\":true");
    assert(!ArmLimit_Active());

    /* 保存过 Flash X 限位标定后，上电先自动升 Z 到 look 高度，再做 X 内端回零。 */
    pairWhenIdle = true;
    disabledAxes = (1u << ROBOT_X_ID) | (1u << ROBOT_Z_ID);
    counts[ROBOT_X_ID] = 35000;
    phase[ROBOT_X_ID] = (uint16_t)(counts[ROBOT_X_ID] + offsets[ROBOT_X_ID]);
    counts[ROBOT_Z_ID] = 37963;
    offsets[ROBOT_Z_ID] = 33300;
    phase[ROBOT_Z_ID] = (uint16_t)(counts[ROBOT_Z_ID] + offsets[ROBOT_Z_ID]);
    motorStatus[ROBOT_X_ID] = motorStatus[ROBOT_Z_ID] = 0;
    xLimitMotion = true;
    buttons = 0;
    Robot_Init();
    poll(1);
    send("{\"t\":\"start\",\"id\":311,\"op\":\"dual\"}\n", 2);
    expect("\"kind\":\"start_done\"");
    expect("\"ok\":false");
    expect("\"reason\":\"busy\"");
    poll(2500);
    assert(ArmEncoder_HasReference(ROBOT_Z_ID));
    assert(ArmEncoder_ReferenceMatches(ROBOT_Z_ID, counts[ROBOT_Z_ID], ARM_LOOK_Z_POS));
    assert(ArmEncoder_HasReference(ROBOT_X_ID));
    assert(ArmEncoder_ReferenceMatches(ROBOT_X_ID, xInnerCounts,
                                       (uint16_t)(xInnerCounts + offsets[ROBOT_X_ID])));
    assert(fabsf(reach.minMm - rIn) < 0.01f);
    assert(fabsf(reach.maxMm - rOut) < 0.01f);
    send("{\"t\":\"calx\",\"id\":309,\"op\":\"status\"}\n", 2);
    expect("\"aligned\":true");
    expect("\"auto_home\":\"done\"");

    /* 自动回零期间 key_stop 能中止，且不向上位机发送 id=0 的 calx 回包。 */
    disabledAxes = (1u << ROBOT_X_ID) | (1u << ROBOT_Z_ID);
    counts[ROBOT_X_ID] = 35000;
    phase[ROBOT_X_ID] = (uint16_t)(counts[ROBOT_X_ID] + offsets[ROBOT_X_ID]);
    counts[ROBOT_Z_ID] = 37963;
    phase[ROBOT_Z_ID] = (uint16_t)(counts[ROBOT_Z_ID] + offsets[ROBOT_Z_ID]);
    motorStatus[ROBOT_X_ID] = motorStatus[ROBOT_Z_ID] = 0;
    tx[0] = 0;
    Robot_Init();
    for (int i = 0; i < 1000 && !ArmLimit_Active(); ++i) poll(1);
    assert(ArmLimit_Active());
    buttons = 128;
    poll(2);
    buttons = 0;
    poll(20);
    assert(!ArmEncoder_HasReference(ROBOT_X_ID));
    assert(!strstr(tx, "calx_done"));

    /* 上电按住 K8 跳过整个自动准备阶段（Z 不升、X 不回零）。 */
    buttons = 128;
    disabledAxes = (1u << ROBOT_X_ID) | (1u << ROBOT_Z_ID);
    counts[ROBOT_X_ID] = 35000;
    phase[ROBOT_X_ID] = (uint16_t)(counts[ROBOT_X_ID] + offsets[ROBOT_X_ID]);
    counts[ROBOT_Z_ID] = 37963;
    phase[ROBOT_Z_ID] = (uint16_t)(counts[ROBOT_Z_ID] + offsets[ROBOT_Z_ID]);
    motorStatus[ROBOT_X_ID] = motorStatus[ROBOT_Z_ID] = 0;
    unsigned beforeLift = liftMoves;
    Robot_Init();
    poll(300);
    buttons = 0;
    poll(20);
    assert(liftMoves == beforeLift);
    assert(!ArmEncoder_HasReference(ROBOT_X_ID));
    assert(!ArmEncoder_HasReference(ROBOT_Z_ID));
    send("{\"t\":\"calx\",\"id\":310,\"op\":\"status\"}\n", 2);
    expect("\"aligned\":false");
    expect("\"auto_home\":\"off\"");

    pairWhenIdle = false;
    motorStatus[ROBOT_X_ID] = motorStatus[ROBOT_Z_ID] = 0;
    xLimitMotion = false;
    savedLimitX = false;
}

int main(void){
#ifndef TEST_GEOMETRY
    /* look 位反馈 +90° 时机械臂朝车右（云台系 -90°），车头 0° 对应反馈约 180.6°。
     * 测试几何另用虚拟坐标（host_hal.h 覆盖为 -180°）。 */
    assert(fabsf(ARM_YAW_ZERO_DEG - 180.6f) < .01f);
    assert(ARM_YAW_RATIO>0);
#endif
    buttons=128;
    Robot_Init();poll(12);
    buttons=0;poll(8);
    assert(!Calibration_Active()&&!jog&&!servo&&!stops);
    send("{\"t\":\"start\",\"id\":1,\"op\":\"dual\"}\n", 2);
    expect("\"kind\":\"start_done\"");
    expect("\"ok\":false");
    expect("\"reason\":\"not_calibrated\"");
    CheckLimits();
    send(LOOK,260);expect("arm_uncalibrated");assert(!jog&&!servo);
    unsigned stopped = stops;
    driveReadyMs=tick+1600;
    send("{\"t\":\"move\",\"id\":4,\"x\":1.9,\"y\":0}\n",240);
    assert(!displayedHostOnline && drivePending && stops==stopped && !*tx);
    /* 到位后还要等 300ms 停稳确认才回报 move_done，多给一个巡检周期。 */
    poll(170);
    expect("move_done");expect("\"ok\":true");assert(rpm==74&&queued[1]==25465);
    /* 动作只按驱动器反馈、堵转、通信和心跳结束；超过旧的 7.8 s 仍应继续执行。 */
    driveReadyMs=tick+9000;
    send("{\"t\":\"move\",\"id\":7,\"x\":0.1,\"y\":0}\n",1600);
    assert(drivePending&&stops==stopped);
    poll(320);
    expect("move_done");expect("\"ok\":true");
    assert(!drivePending);
    driveReadyMs=tick+1000;
    send("{\"t\":\"move\",\"id\":4,\"x\":3.9,\"y\":0}\n",20);
    assert(drivePending);
    if (strstr(tx,"duration_range")) { fprintf(stderr,"long move unexpectedly rejected: %s\n",tx);exit(1); }
    send("{\"t\":\"stop\",\"id\":8}\n",1);
    assert(!drivePending);
    CheckDriveEndpoint();
    motorStatus[ROBOT_X_ID]|=ZDT_STATUS_STALL_PROTECTION;
    poll(12);send(LOOK,2);expect("axis_stall");
    motorStatus[ROBOT_X_ID]=0;
    send("{\"t\":\"actuate\",\"id\":6,\"mech\":5,\"code\":59,\"params\":{\"x\":0,\"y\":0,\"z\":0}}\n",2);
    expect("invalid_request");
    send(FETCH,1);expect("arm_uncalibrated");
#ifdef TEST_GEOMETRY
    lift.mmPerRev=160;lift.zeroMm=0;lift.minMm=4;lift.maxMm=90;
    reach.mmPerRev=-240;reach.zeroMm=130;reach.minMm=128;reach.maxMm=190;
    offsets[ROBOT_X_ID]=63000;offsets[ROBOT_Z_ID]=33300;
    phase[ROBOT_X_ID]=phase[ROBOT_Z_ID]=50000;
    for(uint8_t id=5;id<=6;++id){
        counts[id]=(int32_t)phase[id]-offsets[id];
        ArmEncoder_SetReference(id,offsets[id]);
    }
    dm.positionRad=-3.14159265f;
    dm.state=1;
    poll(12);
    CheckStart();
    CheckRingRoundTrip();
    send("{\"t\":\"stop\",\"id\":96}\n",2);
    /* 模拟一份落在新物理行程内的毫米标定，驱动器零点与机械端点不同。 */
    lift.mmPerRev=80;lift.zeroMm=43;lift.minMm=42;lift.maxMm=90;
    reach.mmPerRev=-240;reach.zeroMm=130;reach.minMm=128;reach.maxMm=190;
    offsets[5]=63000;offsets[6]=33300;
    phase[5]=50000;phase[6]=50000;
    for(uint8_t id=5;id<=6;++id){
        counts[id]=(int32_t)phase[id]-offsets[id];
        ArmEncoder_SetReference(id,offsets[id]);
    }
    poll(12);
    unsigned beforeMoveServo=servo;
    send(MOVE,135);expect("\"stage\":\"moved\"");assert(servo==beforeMoveServo);
    assert(abs((int)counts[6]-13926)<20);
    unsigned beforeTransferServo=servo;
    failStop=true;send(FETCH,190);expect("\"stage\":\"retract\"");expect("\"committed\":true");expect("\"count\":1");
    expect("\"kind\":\"mcu_error\",\"ok\":false,\"data\":{\"reason\":\"deck_reconcile\"");
    assert(servo>beforeTransferServo);
    failStop=false;send("{\"t\":\"ping\",\"id\":40}\n",1);expect("\"last_id\":12");expect("\"count\":1");
    expect("\"reconcile\":true");
    send("{\"t\":\"stop\",\"mech\":5}\n",2);
    unsigned afterRelease = servo;
    send(FETCH,5);expect("deck_reconcile");
    assert(servo == afterRelease);
    send("{\"t\":\"stop\",\"id\":97,\"mech\":5,\"ack_last_id\":12}\n",2);
    expect("\"ok\":true");
    send(MOVE,130);expect("\"stage\":\"moved\"");
    tap(128,8);assert(!Operator_Holding()&&!Calibration_Active());
    counts[6]=0; /* 仅 0x36 归零，0x31 仍在原位置。 */
    send(MOVE,80);expect("axis_reference_lost");
    assert(!ArmEncoder_HasReference(ROBOT_Z_ID));
#else
    send(MOVE,2);expect("arm_uncalibrated");
#endif
    CheckManualJog();
    CheckJogStallFlags();
    CheckReferenceCapture();
    CheckCadReferences();
    tap(128,9);tap(128,9);
    CheckPlanarArm();
    CheckLongJog();
#ifndef TEST_GEOMETRY
    CheckLookWithoutTeaching();
    CheckStart();
    CheckAutoCadTransfer();
    CheckYawSafeZone();
    CheckDeckRegistration();
#endif
    CheckXLimitCalibration();
    puts("PASS link, continuous jog, measured-position correction and fixed look without teaching");
}
