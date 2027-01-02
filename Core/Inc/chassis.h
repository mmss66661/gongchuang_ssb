#ifndef CHASSIS_H
#define CHASSIS_H

#include "main.h"
#include "kinematics.h"
#include <stdbool.h>

#define CHASSIS_FORWARD_PULSES 800u
#define CHASSIS_STRAFE_PULSES  800u
#define CHASSIS_SPEED_RPM      30u
#define CHASSIS_ACCELERATION   100u

typedef enum
{
    CHASSIS_STAGE_WAIT,
    CHASSIS_STAGE_ENABLE,
    CHASSIS_STAGE_FORWARD,
    CHASSIS_STAGE_LEFT,
    CHASSIS_STAGE_RIGHT,
    CHASSIS_STAGE_REVERSE,
    CHASSIS_STAGE_DONE,
    CHASSIS_STAGE_CHECK_LINK
} ChassisStage;

extern volatile ChassisStage chassis_dbg_stage;
extern volatile HAL_StatusTypeDef chassis_dbg_status;
extern volatile uint8_t chassis_dbg_motor_id;
extern volatile uint8_t chassis_dbg_motor_flags[4];
extern volatile uint8_t chassis_dbg_online_mask;
extern volatile int32_t chassis_dbg_travel[4];
extern volatile HAL_StatusTypeDef chassis_dbg_probe_status[4];

HAL_StatusTypeDef Chassis_RunStartupDemo(uint32_t bootMs);

/* Begin 返回 NULL 表示已接收。Poll 返回 HAL_BUSY 时，继续调度其他任务。 */
const char *Chassis_BeginMove(float xMeters, float yMeters);
const char *Chassis_BeginTurn(float degrees, float degreesPerSec);
HAL_StatusTypeDef Chassis_Poll(const char **reason);
HAL_StatusTypeDef Chassis_Stop(void);
/* 停机前正在执行的底盘阶段及轮驱地址，广播同步时地址为 0。 */
const char *Chassis_StopPhase(uint8_t *address);
/* 平移结束时，返回超出精定位窗口最多的轮子和偏差计数，正值为多走。 */
bool Chassis_TravelError(uint8_t *address, int32_t *error);

/* 最近一段已完成运动的轮式里程估计，世界位姿从启动时的车体中心起算。
 * 转向校正段也累计。停机打断的残余位移和打滑不包含在内。 */
bool Chassis_GetOdometry(BodyMotion *last, BodyMotion *world);

#endif
