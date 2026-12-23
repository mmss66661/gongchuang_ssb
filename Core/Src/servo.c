#include "servo.h"
#include "arm_config.h"
#include "tim.h"

#define TRAY_US(deg) (ARM_TRAY_MIN_US + (deg) * (ARM_TRAY_MAX_US - ARM_TRAY_MIN_US) / ARM_TRAY_MAX_DEG)
_Static_assert(TRAY_US(ARM_TRAY_FIRST_DEG) == 2500u &&
               TRAY_US(ARM_TRAY_SECOND_DEG) == 1640u &&
               TRAY_US(ARM_TRAY_THIRD_DEG) == 774u, "Check measured tray pulses");

/* TIM4 每个计数为 1 us。上电仅配置引脚，两路分别在显式指令后启动。
 * current 仅为正在发送的角度，三线舵机没有实际位置反馈。 */
typedef struct
{
    bool started, busy, initialWait;
    uint16_t current, target;
    uint32_t lastStep, startMs;
} ServoState;

static ServoState servos[SERVO_COUNT];
static const uint32_t channels[SERVO_COUNT] = {TIM_CHANNEL_1, TIM_CHANNEL_2};

bool Servo_InRange(ServoId id, int degrees)
{
    if (degrees < 0) return false;
    if (id == SERVO_GRIP) return (unsigned)degrees <= ARM_GRIP_MAX_DEG;
    return id == SERVO_TRAY && (unsigned)degrees <= ARM_TRAY_MAX_DEG;
}

uint16_t Servo_PulseUs(ServoId id, uint16_t degrees)
{
    if (!Servo_InRange(id, degrees)) return 0;
    if (id == SERVO_GRIP)
    {
        /* 使用夹爪开度插值，保留三个精确脉宽，避免按舵机轴角度换算。 */
        uint32_t base = ARM_GRIP_CLOSE_US, end = ARM_GRIP_PARTIAL_US;
        if (degrees > ARM_GRIP_HALF_DEG)
        {
            degrees -= ARM_GRIP_HALF_DEG;
            base = ARM_GRIP_PARTIAL_US;
            end = ARM_GRIP_OPEN_US;
        }
        return (uint16_t)(base - ((base - end) * degrees + ARM_GRIP_HALF_DEG / 2u) /
                                  ARM_GRIP_HALF_DEG);
    }
    return TRAY_US(degrees);
}

uint16_t Servo_Commanded(ServoId id)
{
    if ((unsigned)id >= SERVO_COUNT || !servos[id].started) return SERVO_UNSET;
    return servos[id].current;
}

HAL_StatusTypeDef Servo_Move(ServoId id, uint16_t degrees)
{
    uint16_t pulse = Servo_PulseUs(id, degrees);
    if (!pulse) return HAL_ERROR;
    ServoState *s = &servos[id];
    if (s->started && s->target == degrees && (s->busy || !s->initialWait))
        return HAL_OK;
    if (!s->started)
    {
        __HAL_TIM_SET_COMPARE(&htim4, channels[id], pulse);
        if (HAL_TIM_PWM_Start(&htim4, channels[id]) != HAL_OK)
        {
            __HAL_TIM_SET_COMPARE(&htim4, channels[id], 0);
            return HAL_ERROR;
        }
        s->started = true;
        s->initialWait = true;
        s->current = degrees;
        s->lastStep = HAL_GetTick();
    }
    s->target = degrees;
    s->startMs = HAL_GetTick();
    s->busy = true;
    return HAL_OK;
}

void Servo_Poll(void)
{
    uint32_t now = HAL_GetTick();
    for (unsigned i = 0; i < SERVO_COUNT; ++i)
    {
        ServoState *s = &servos[i];
        if (!s->busy) continue;
        if (s->target != s->current && now - s->lastStep >= 20u)
        {
            int change = (int)s->target - s->current;
            /* 夹爪每周期约 33 us，维持原来的脉宽变化速率。 */
            int step = i == SERVO_GRIP ? 6 : 5;
            if (change > step) change = step;
            if (change < -step) change = -step;
            s->current = (uint16_t)(s->current + change);
            __HAL_TIM_SET_COMPARE(&htim4, channels[i], Servo_PulseUs((ServoId)i, s->current));
            s->lastStep = now;
        }
        uint32_t wait = i == SERVO_GRIP ? ARM_GRIP_WAIT_MS : ARM_TRAY_WAIT_MS;
        if (s->current == s->target && (!s->initialWait || now - s->startMs >= wait) &&
            now - s->lastStep >= 150u)
        {
            s->busy = false;
            s->initialWait = false;
        }
    }
}

bool Servo_Busy(ServoId id)
{
    return (unsigned)id < SERVO_COUNT && servos[id].busy;
}

void Servo_Hold(void)
{
    /* 取消后续插值，不断开保持力，不自动张爪。 */
    for (unsigned i = 0; i < SERVO_COUNT; ++i)
    {
        if (servos[i].busy) servos[i].initialWait = true;
        servos[i].target = servos[i].current;
        servos[i].busy = false;
    }
}
