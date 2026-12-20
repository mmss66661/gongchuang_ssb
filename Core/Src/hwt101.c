#include "hwt101.h"
#include "robot_config.h"
#include <math.h>
#include <string.h>

/* 维特标准 UART 协议，0x52 / 0x53 的 Z 分量均为第 6、7 字节（从 0 起）。 */
static uint8_t frame[11];
static uint8_t used;
static HWT101_Sample sample;

/* 以窗口起点为原点，在线拟合 Δyaw = bias * t。无需保存整段高频数据。 */
typedef struct
{
    uint32_t elapsedMs;
    unsigned count;
    float startHeading;
    float angle;
    float sumTT, sumTA, sumAA;
} BiasWindow;

static BiasWindow window;
static bool motionBlocked;
static uint32_t lastMotionMs;

static float WrapDegrees(float angle)
{
    angle = fmodf(angle, 360.0f);
    if (angle > 180.0f) angle -= 360.0f;
    if (angle < -180.0f) angle += 360.0f;
    return angle;
}

void HWT101_Reset(void)
{
    used = 0;
    sample = (HWT101_Sample){0};
    window = (BiasWindow){0};
    motionBlocked = false;
}

void HWT101_SetMotion(bool active, uint32_t nowMs)
{
    if (active)
    {
        if (!motionBlocked) window = (BiasWindow){0};
        motionBlocked = true;
        lastMotionMs = nowMs;
    }
    else if (motionBlocked && nowMs - lastMotionMs >= ROBOT_IMU_SETTLE_MS)
    {
        motionBlocked = false;
    }
}

HWT101_Sample HWT101_Read(uint32_t nowMs)
{
    HWT101_Sample result = sample;
    result.yawValid &= (nowMs - sample.yawMs < ROBOT_IMU_STALE_MS);
    result.rateValid &= (nowMs - sample.rateMs < ROBOT_IMU_STALE_MS);
    result.biasReady &= result.yawValid;
    return result;
}

bool HWT101_Zero(uint32_t nowMs)
{
    if (!HWT101_Read(nowMs).yawValid)
    {
        return false;
    }
    sample.headingDeg = 0.0f;
    sample.yawDeg = 0.0f;
    window = (BiasWindow){0};
    return true;
}

static void LearnBias(float delta, uint32_t dtMs, float previousHeading)
{
    float dt = 0.001f * dtMs;
    /* 允许报文抖动及角度量化。较大的手动转动也会中止静置采样。 */
    if (fabsf(delta) > ROBOT_IMU_MAX_BIAS_DPS * dt + 0.025f)
    {
        window = (BiasWindow){0};
        return;
    }
    if (!window.count) window.startHeading = previousHeading;
    window.elapsedMs += dtMs;
    window.angle += delta;
    float t = 0.001f * window.elapsedMs;
    window.sumTT += t * t;
    window.sumTA += t * window.angle;
    window.sumAA += window.angle * window.angle;
    ++window.count;
    if (window.elapsedMs < ROBOT_IMU_BIAS_WINDOW_MS) return;

    float slope = window.sumTA / window.sumTT;
    float residual = window.sumAA - slope * window.sumTA;
    /* 非匀速的晃动不作零偏。已校准时仅跟踪缓慢变化，模块自行消漂至零也可重锁。 */
    bool stable = residual <= window.count * 0.05f * 0.05f;
    bool tracking = sample.biasReady && fabsf(slope - sample.biasDps) <= ROBOT_IMU_TRACK_DPS;
    bool acquire = !sample.biasReady || fabsf(slope) <= 0.03f;
    if (stable && (acquire || tracking) && fabsf(slope) <= ROBOT_IMU_MAX_BIAS_DPS)
    {
        /* 跟踪时平滑相邻窗口，减小量化、串口时序抖动对下一次转向的影响。 */
        sample.biasDps = acquire ? slope : 0.5f * (sample.biasDps + slope);
        sample.biasReady = true;
        /* 只回扣本次已确认静置窗口的漂移，保留此前真实转过的角度。 */
        sample.headingDeg = window.startHeading;
    }
    window = (BiasWindow){0};
}

static void UpdateHeading(float rawYaw, uint32_t nowMs)
{
    uint32_t dtMs = nowMs - sample.yawMs;
    if (!sample.yawValid || dtMs >= ROBOT_IMU_STALE_MS)
    {
        /* 首帧或恢复通信时重新建立基准，避免虚构断线期间的转角。 */
        window = (BiasWindow){0};
        sample.biasReady = false;
        sample.biasDps = 0.0f;
    }
    else
    {
        float delta = WrapDegrees(rawYaw - sample.rawYawDeg);
        float previousHeading = sample.headingDeg;
        sample.headingDeg += delta - sample.biasDps * (0.001f * dtMs);
        if (!motionBlocked)
        {
            LearnBias(delta, dtMs, previousHeading);
        }
    }
    sample.rawYawDeg = rawYaw;
    sample.yawDeg = WrapDegrees(sample.headingDeg);
    sample.yawMs = nowMs;
    sample.yawValid = true;
}

static void Decode(uint32_t nowMs)
{
    int16_t raw = (int16_t)(((uint16_t)frame[7] << 8) | frame[6]);
    float scaled = ROBOT_IMU_SIGN * raw / 32768.0f;
    if (frame[1] == 0x52)
    {
        sample.rateDps = scaled * 2000.0f;
        sample.rateMs = nowMs;
        sample.rateValid = true;
        if (fabsf(sample.rateDps) > ROBOT_IMU_MAX_BIAS_DPS)
        {
            HWT101_SetMotion(true, nowMs);
        }
    }
    else if (frame[1] == 0x53)
    {
        UpdateHeading(scaled * 180.0f, nowMs);
    }
}

void HWT101_Feed(uint8_t byte, uint32_t nowMs)
{
    if (used == 0 && byte != 0x55) return;
    frame[used++] = byte;
    if (used < sizeof(frame)) return;

    uint8_t sum = 0;
    for (unsigned i = 0; i < sizeof(frame) - 1; ++i)
    {
        sum += frame[i];
    }
    if (sum == frame[10])
    {
        Decode(nowMs);
        used = 0;
        return;
    }

    /* 丢字节时，下一帧的帧头可能已经出现在本帧里。 */
    uint8_t start = 1;
    while (start < sizeof(frame) && frame[start] != 0x55) ++start;
    used = sizeof(frame) - start;
    memmove(frame, frame + start, used);
}
