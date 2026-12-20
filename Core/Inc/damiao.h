#ifndef DAMIAO_H
#define DAMIAO_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    bool online;
    bool angleValid;
    bool positionMode;
    bool busFault;
    uint8_t state;       /* 0 失能，1 使能，8..15 故障 */
    uint8_t mosC;
    uint8_t rotorC;
    float positionRad;   /* 电机输出轴，按驱动器的 PMAX 反算 */
    float maxRad;
    uint32_t sequence;
} DmFeedback;

void DM_Init(void);
void DM_Poll(void);
DmFeedback DM_Read(void);
bool DM_Enable(void);
bool DM_Position(float positionRad, float maxRadPerSec);
bool DM_Stop(void);

#endif
