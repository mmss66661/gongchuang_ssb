#ifndef ARM_ENCODER_H
#define ARM_ENCODER_H

#include "arm_config.h"
#include "main.h"
#include <stdbool.h>

/* 0x31 单圈原始读数。0 和 65535 均有效，通信失败或数据过期另行报告。 */
void ArmEncoder_Init(void);
HAL_StatusTypeDef ArmEncoder_Poll(uint8_t id);
bool ArmEncoder_Get(uint8_t id, uint16_t *phase);

/* 毫米标定时配对 0x31 和 0x36，参考关系只在当前上电有效。 */
void ArmEncoder_SetReference(uint8_t id, int64_t offset);
/* X 轴硬限位对齐：同时写入 0x36 参考偏移和 0x31 相位偏移。 */
void ArmEncoder_SetXReference(int64_t offset, uint16_t phaseOffset);
void ArmEncoder_ClearReference(uint8_t id);
bool ArmEncoder_HasReference(uint8_t id);
bool ArmEncoder_UnwrappedPosition(uint8_t id, int64_t counts, int32_t *position);
bool ArmEncoder_ReferenceMatches(uint8_t id, int64_t counts, int32_t position);
bool ArmEncoder_Coordinate(const ArmAxis *axis, uint16_t phase, float *mm);
bool ArmEncoder_CoordinateAt(const ArmAxis *axis, int32_t position, float *mm);
bool ArmEncoder_Pulses(uint8_t id, float counts, int32_t *pulses);

#endif
