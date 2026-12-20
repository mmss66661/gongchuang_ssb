#ifndef HWT101_H
#define HWT101_H

#include <stdbool.h>
#include <stdint.h>

/* 在主循环中使用。航向角与角速度有各自的有效期。 */
typedef struct
{
    float yawDeg;         /* 补偿后的相对航向，折回 ±180°，供小屏显示 */
    float headingDeg;     /* 同一航向的连续值，供底盘相对转向使用 */
    float rawYawDeg;      /* 原始角度，已按安装方向修正 */
    float rateDps;        /* 模块 0x52 的 Z 角速度，用于排除运动 */
    float biasDps;        /* 静止时由 0x53 估计的航向漂移速度 */
    bool biasReady;
    uint32_t yawMs;
    uint32_t rateMs;
    bool yawValid;
    bool rateValid;
} HWT101_Sample;

void HWT101_Reset(void);
/* 在处理本轮串口缓存前调用，覆盖移动、转向和取放的整个过程。 */
void HWT101_SetMotion(bool active, uint32_t nowMs);
void HWT101_Feed(uint8_t byte, uint32_t nowMs);
HWT101_Sample HWT101_Read(uint32_t nowMs);
bool HWT101_Zero(uint32_t nowMs);

#endif
