#ifndef ROBOT_DEVICES_H
#define ROBOT_DEVICES_H

#include "main.h"
#include "protocol.h"

typedef enum
{
    ALIGN_SOURCE, LOWER_SOURCE, GRIP, LIFT_SOURCE,
    ALIGN_DEST, LOWER_DEST, RELEASE, RETRACT, MOVE_TOOL
} OperatorStage;

typedef struct
{
    OperatorCode code;
    float x, y, baseZ; /* 51~55 用米；56~57 为 X 单圈、达妙角度、Z 锁定单圈。 */
    uint8_t slot;      /* 0..2 */
    bool loading;      /* true: 外部 -> 甲板，false: 甲板 -> 外部 */
    bool look;
} Transfer;

/* 检查内外两个目标及中间姿态，全部校验通过后才允许进入执行阶段。 */
const char *Operator_Prepare(const Transfer *job);
bool Operator_Calibrated(void);
const char *Operator_Service(void);
bool Operator_Holding(void);
bool Operator_WaitingForLook(void);
bool Operator_LookReady(void);
void Operator_ResetLook(void);
const char *Operator_PlaneFeedback(uint16_t *x, uint16_t *z, int32_t *yawMilliDeg);

/* 每次只推进当前阶段。HAL_BUSY 等待下次轮询，HAL_OK 表示到位已确认。
 * 失败时 reason 为静态英文标识，如 grip_empty、limit_switch。 */
HAL_StatusTypeDef Operator_Step(const Transfer *job, OperatorStage stage, const char **reason);
/* 立即取消动作，清除驱动的子状态。HAL_ERROR 表示停机失败。 */
HAL_StatusTypeDef Operator_Stop(void);
/* 上电自动准备：只把 Z 轴升到固定 look 高度，供随后 X 轴内端回零避让。
 * start=true 初始化并计算目标，之后重复调用推进；HAL_BUSY 等待，HAL_OK 到位。 */
HAL_StatusTypeDef Operator_AutoLookZ(bool start, const char **reason);

/* SPI1: SCK=PA5, MOSI=PA7, CS=PA4, RESET=PB0, DC=PB1。
 * Write 立即复制任务码。Poll 在整帧发完后返回 HAL_OK。 */
void Display_Init(void);
HAL_StatusTypeDef Display_Write(const char *utf8, uint16_t picked, uint16_t placed);
void Display_SetCounts(uint16_t picked, uint16_t placed);
HAL_StatusTypeDef Display_Poll(void);
/* 鹿小班 240×240 小屏使用 SPI3，在主循环中独立更新。 */
void StatusDisplay_Poll(bool hostOnline, Command command, uint32_t id, uint8_t loaded);

#endif
