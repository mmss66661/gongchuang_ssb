#include "arm_encoder.h"
#include "arm_travel.h"
#include "zdt_stepper.h"

#define PHASE_STALE_MS 700u

typedef struct
{
    uint16_t phase;
    uint32_t updatedMs;
    bool valid;
} EncoderSample;

static EncoderSample x, z;

static EncoderSample *SampleFor(uint8_t id)
{
    if (id == ROBOT_X_ID) return &x;
    if (id == ROBOT_Z_ID) return &z;
    return NULL;
}

void ArmEncoder_Init(void)
{
    x = (EncoderSample){0};
    z = (EncoderSample){0};
}

HAL_StatusTypeDef ArmEncoder_Poll(uint8_t id)
{
    EncoderSample *sample = SampleFor(id);
    if (!sample) return HAL_ERROR;
    uint16_t phase;
    HAL_StatusTypeDef status = ZDT_PollEncoder(id, &phase);
    if (status == HAL_BUSY) return status;
    sample->valid = status == HAL_OK;
    if (sample->valid)
    {
        sample->phase = phase;
        sample->updatedMs = HAL_GetTick();
    }
    return status;
}

bool ArmEncoder_Get(uint8_t id, uint16_t *phase)
{
    return ArmEncoder_Sample(id, phase, NULL);
}

bool ArmEncoder_Sample(uint8_t id, uint16_t *phase, uint32_t *updatedMs)
{
    const EncoderSample *sample = SampleFor(id);
    if (!sample || !phase || !sample->valid || HAL_GetTick() - sample->updatedMs >= PHASE_STALE_MS)
        return false;
    *phase = sample->phase;
    if (updatedMs) *updatedMs = sample->updatedMs;
    return true;
}

/* 保留机械行程内的目标脉冲取整。单圈读数没有圈数信息，不能在此当作行程。 */
bool ArmEncoder_Pulses(uint8_t id, float counts, int32_t *pulses)
{
    int32_t end = ArmEndCounts(id);
    if (!end || !isfinite(counts)) return false;
    float distance = end > 0 ? counts : -counts;
    float span = end > 0 ? end : -end;
    if (distance < -0.5f || distance > span + 0.5f) return false;
    if (pulses)
    {
        uint8_t dir = end > 0 ? ZDT_MOTOR_DIR_CW : ZDT_MOTOR_DIR_CCW;
        int32_t limit = (int32_t)ArmRemainingPulses(id, 0, dir);
        int32_t n = (int32_t)lroundf(distance * ZDT_PULSES_PER_REVOLUTION /
                                    ZDT_POSITION_COUNTS_PER_REV);
        if (n > limit) n = limit;
        *pulses = end > 0 ? n : -n;
    }
    return true;
}
