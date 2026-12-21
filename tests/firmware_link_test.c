/* 主机模拟中断、总线与执行器，走真实协议和 Robot_Poll 调度。 */
#include "robot.h"
#include "robot_devices.h"
#include "robot_uart.h"
#include "arm_demo.h"
#include "arm_encoder.h"
#include "arm_calibration.h"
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
static int64_t counts[7];
static int32_t queued[5];
static unsigned rpm, servo, jog, stops;
static bool saved, failStop, stale;
static CameraPose pose;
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
bool DM_Position(float p,float v){assert(v>0&&fabsf(p)<=dm.maxRad);dm.positionRad=p;return true;}
bool DM_Stop(void){dm.state=0;return !failStop;}
bool ArmDemo_Active(void){return false;}
bool ArmDemo_Moving(void){return false;}
void ArmDemo_Init(void){}
void ArmDemo_Poll(bool busy){}
bool ArmDemo_Stop(const char *s){return true;}
const DemoView *ArmDemo_View(void){return NULL;}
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
void StatusDisplay_Poll(bool b,Command c,uint32_t id,uint8_t count){}
void HWT101_Reset(void){}
void HWT101_Feed(uint8_t b,uint32_t ms){}
void HWT101_SetMotion(bool b,uint32_t ms){}
HWT101_Sample HWT101_Read(uint32_t ms){return (HWT101_Sample){.yawValid=true,.yawMs=ms};}
void CalibrationStore_Load(ArmAxis *a,ArmAxis *b){}
bool CalibrationStore_Save(const ArmAxis *a){return true;}
bool CalibrationStore_GripReady(void){return true;}
bool CalibrationStore_ClearGrip(void){return true;}
bool CalibrationStore_SaveAngle(ServoPoint p,uint16_t d){return true;}
uint16_t CalibrationStore_GetAngle(ServoPoint p){const uint16_t values[]={180,90,0,0,270,154,37};return values[p];}
bool CalibrationStore_ReadCamera(CameraPose *p){if(p)*p=pose;return saved;}
bool CalibrationStore_SaveCamera(CameraPose p){pose=p;return saved=true;}
bool Servo_InRange(ServoId id,int angle){return angle>=0&&angle<=270;}
uint16_t Servo_Commanded(ServoId id){return 90;}
void Servo_Hold(void){}
void Servo_Poll(void){}
bool Servo_Busy(ServoId id){return false;}
HAL_StatusTypeDef Servo_Move(ServoId id,uint16_t angle){servo++;return HAL_OK;}
HAL_StatusTypeDef ZDT_PollEncoder(uint8_t id,uint16_t *p){*p=phase[id];return HAL_OK;}
bool ZDT_MonitorPoll(void){
    if(tick%40==0){ArmEncoder_Poll(5);ArmEncoder_Poll(6);}
    return false;
}
void ZDT_CancelRequest(void){}
ZDT_Feedback ZDT_GetFeedback(uint8_t a){return (ZDT_Feedback){true,true,3,tick};}
HAL_StatusTypeDef ZDT_PollFlags(uint8_t a,uint8_t *f){*f=3;return HAL_OK;}
HAL_StatusTypeDef ZDT_PollEnable(uint8_t a){return HAL_OK;}
HAL_StatusTypeDef ZDT_PollPosition(uint8_t a,int64_t *p){*p=counts[a];return HAL_OK;}
HAL_StatusTypeDef ZDT_PollAbsolute(uint8_t a,int32_t p,uint16_t r,uint8_t acc){
    counts[a]=lround(p*65536./3200);return HAL_OK;
}
HAL_StatusTypeDef ZDT_PollJog(uint8_t a,uint8_t d,uint16_t n){
    assert(n<=256&&n>0);jog++;
    if(!stale)phase[a]+=(d?-1:1)*lround(n*65536./3200);
    return HAL_OK;
}
HAL_StatusTypeDef ZDT_PollQueue(uint8_t a,uint8_t d,uint16_t r,uint8_t acc,uint32_t n){
    assert(a>=1&&a<=4);queued[a]=d?-(int)n:(int)n;rpm=r;return HAL_OK;
}
HAL_StatusTypeDef ZDT_PollSync(void){
    for(int i=1;i<=4;i++)counts[i]+=lround(queued[i]*65536./3200);
    return HAL_OK;
}
HAL_StatusTypeDef ZDT_Stepper_Stop(uint8_t id){stops++;return HAL_OK;}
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
int main(void){
    Robot_Init();poll(12);
    send(LOOK,1);expect("look_unset");assert(!jog&&!servo);
    send("{\"t\":\"move\",\"id\":4,\"x\":1.9,\"y\":0}\n",45);
    expect("move_done");expect("\"ok\":true");assert(rpm==74&&queued[1]==25465);
    send("{\"t\":\"move\",\"id\":4,\"x\":3.9,\"y\":0}\n",1);expect("duration_range");
    send("{\"t\":\"stop\",\"id\":8}\n",1);
    tap(128,9);tap(64,9);assert(Calibration_View()->page==CAL_CAMERA);
    tap(64,265);assert(saved&&pose.x==50300&&pose.z==48000);
    tap(128,9);tap(128,9);assert(!Calibration_Active());
    Calibration_Init();poll(11);send(LOOK,1);expect("look_turn_unconfirmed");
    tap(128,9);tap(64,9);poll(25);tap(64,8);tap(128,9);tap(128,9);
    assert(Calibration_CameraReady());send(LOOK,60);expect("\"stage\":\"look\"");assert(!jog&&!servo&&Operator_Holding());
    send("{\"t\":\"stop\",\"id\":20}\n",2);expect("stop_done");assert(!Operator_Holding());
    phase[5]=50000;phase[6]=40100;dm.positionRad=-2.8f;poll(12);
    send(LOOK,160);expect("\"stage\":\"look\"");assert(jog>0&&!servo&&Operator_Holding());
    assert(abs(phase[5]-pose.x)<=64&&abs(phase[6]-pose.z)<=64);
    poll(60);expect("host_timeout");assert(!Operator_Holding()&&stops);
    phase[6]=64000-70;stale=true;poll(12);unsigned before=jog;
    send(LOOK,70);assert(jog==before+1&&!*tx);
    send("{\"t\":\"stop\",\"id\":21}\n",1);expect("stopped");stale=false;
    phase[6]=15000;poll(12);send(LOOK,2);expect("look_out_of_range");
    send("{\"t\":\"actuate\",\"id\":6,\"mech\":5,\"code\":56,\"params\":{\"x\":0,\"y\":0,\"z\":0}}\n",2);
    expect("invalid_request");
    send(FETCH,1);expect("arm_uncalibrated");
#ifdef TEST_GEOMETRY
    lift.zeroMm=0;lift.minMm=0;lift.maxMm=125;
    reach.zeroMm=120;reach.minMm=120;reach.maxMm=237;
    send(MOVE,80);expect("\"stage\":\"moved\"");assert(!servo);
    assert(abs((int)counts[6]-49152)<20);
    failStop=true;send(FETCH,115);expect("\"stage\":\"retract\"");expect("\"committed\":true");expect("\"count\":1");
    failStop=false;send("{\"t\":\"ping\",\"id\":40}\n",1);expect("\"last_id\":12");expect("\"count\":1");
    send(MOVE,70);expect("\"stage\":\"moved\"");
    tap(128,8);assert(!Operator_Holding()&&!Calibration_Active());
#else
    send(MOVE,2);expect("arm_uncalibrated");
#endif
    puts("PASS firmware link: 1.90m, look, flash confirmation, watchdog, bounds, FIFO and tool move");
}
