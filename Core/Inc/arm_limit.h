#ifndef ARM_LIMIT_H
#define ARM_LIMIT_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* X 轴两端硬限位慢速探测（串口 calx home_in/home_out 使用）。
 * direction 为 ZDT 电机方向：CW(0)=收回/内端，CCW(1)=伸出/外端。 */
bool ArmLimit_Active(void);
const char *ArmLimit_Start(uint8_t direction);
HAL_StatusTypeDef ArmLimit_Step(const char **reason);
int64_t ArmLimit_Counts(void);
uint16_t ArmLimit_Phase(void);
bool ArmLimit_Stalled(void);
void ArmLimit_Abort(void);

#endif
