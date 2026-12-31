#ifndef ARM_CALIBRATION_H
#define ARM_CALIBRATION_H

#include "arm_config.h"
#include "main.h"
#include "servo.h"
#include <stdbool.h>

typedef enum
{
    CAL_OFF, CAL_SELECT, CAL_EXISTING, CAL_LOW, CAL_LOW_MM, CAL_HIGH, CAL_HIGH_MM,
    CAL_REVIEW, CAL_REFERENCE, CAL_DONE, CAL_FAULT, CAL_SERVO, CAL_GRIP_CLEAR,
    CAL_CAD_REFERENCE
} CalPage;

typedef struct
{
    CalPage page;
    ArmAxis *axis;
    ArmAxis candidate;
    int64_t counts;
    bool positionValid;
    bool moving;
    bool enabled;
    bool newCalibration;
    ServoPoint servoPoint;
    uint16_t servoAngle;
    bool servoPreview;
    uint8_t pressedKeys; /* K1 对应 bit0，按下为 1 */
    uint16_t jogRpm;
    uint8_t faultCommand;
    int faultData;      /* -1 表示没有匹配的回包 */
    int32_t tenthsMm;
    const char *notice;
} CalView;

void Calibration_Init(void);
void Calibration_Poll(bool idle, bool monitorBusy);
bool Calibration_Active(void);
bool Calibration_Abort(void);
const CalView *Calibration_View(void);
bool Calibration_CadPending(uint8_t id);
HAL_StatusTypeDef Calibration_PollCadReference(uint8_t id, bool start);

/* X 轴两端硬限位标定（串口 calx 命令使用）。 */
bool Calibration_XLimitSaved(void);
bool Calibration_ApplyXLimit(const ArmAxis *axis,
                             int64_t innerCounts, uint16_t innerPhase,
                             int64_t outerCounts, uint16_t outerPhase, bool save);
bool Calibration_AlignSavedXLimit(int64_t counts, uint16_t phase);
/* 读取最近一次有效轴标定（不受失能后基准清除影响），供示教姿态换算使用。 */
bool Calibration_SavedAxis(uint8_t id, ArmAxis *axis);

#endif
