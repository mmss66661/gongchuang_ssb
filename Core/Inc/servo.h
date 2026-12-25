#ifndef SERVO_H
#define SERVO_H

#include "main.h"
#include <stdbool.h>

typedef enum { SERVO_GRIP, SERVO_TRAY, SERVO_COUNT } ServoId;
typedef enum
{
    GRIP_OPEN, GRIP_PARTIAL, GRIP_CLOSE, GRIP_TIGHT,
    TRAY_FIRST, TRAY_SECOND, TRAY_THIRD, SERVO_POINTS
} ServoPoint;

#define SERVO_UNSET UINT16_MAX

static inline ServoId Servo_ForPoint(ServoPoint point)
{
    return point < TRAY_FIRST ? SERVO_GRIP : SERVO_TRAY;
}

/* PB6 的 degrees 表示夹爪开度，0 夹紧、180 为实测张开、195 为 look 位再张开 15°。PB7 仍使用料盘舵机角度。 */
bool Servo_InRange(ServoId id, int degrees);
HAL_StatusTypeDef Servo_Move(ServoId id, uint16_t degrees);
void Servo_Poll(void);
void Servo_Hold(void);
bool Servo_Busy(ServoId id);
uint16_t Servo_Commanded(ServoId id);
uint16_t Servo_PulseUs(ServoId id, uint16_t degrees);

#endif
