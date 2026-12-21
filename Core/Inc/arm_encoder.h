#ifndef ARM_ENCODER_H
#define ARM_ENCODER_H

#include "arm_config.h"
#include "main.h"
#include <stdbool.h>

/* 0x31 单圈原始读数。0 和 65535 均有效，通信失败或数据过期另行报告。 */
void ArmEncoder_Init(void);
HAL_StatusTypeDef ArmEncoder_Poll(uint8_t id);
bool ArmEncoder_Get(uint8_t id, uint16_t *phase);
bool ArmEncoder_Sample(uint8_t id, uint16_t *phase, uint32_t *updatedMs);

/* 自动取放使用独立的机械行程坐标，不以单圈原值换算目标脉冲。 */
bool ArmEncoder_Pulses(uint8_t id, float counts, int32_t *pulses);

#endif
