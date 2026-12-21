#ifndef CALIBRATION_STORE_H
#define CALIBRATION_STORE_H

#include "arm_config.h"
#include "servo.h"
#include <stdbool.h>

void CalibrationStore_Load(ArmAxis *z, ArmAxis *x);
bool CalibrationStore_Save(const ArmAxis *axis);
uint16_t CalibrationStore_GetAngle(ServoPoint point);
bool CalibrationStore_AngleSaved(ServoPoint point);
bool CalibrationStore_GripReady(void);
bool CalibrationStore_ClearGrip(void);
bool CalibrationStore_SaveAngle(ServoPoint point, uint16_t degrees);
bool CalibrationStore_ReadCamera(CameraPose *pose);
bool CalibrationStore_SaveCamera(CameraPose pose);

#endif
