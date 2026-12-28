#include "arm_encoder.h"
#include "arm_travel.h"
#include "zdt_stepper.h"
#include <stdlib.h>

#define PHASE_STALE_MS 700u

typedef struct
{
    uint16_t phase;
    uint32_t updatedMs;
    bool valid;
    bool referenced;
    int64_t offset;
} EncoderSample;

static EncoderSample x, z;
uint16_t xPhaseOffset;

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
    xPhaseOffset = 0;
}

HAL_StatusTypeDef ArmEncoder_Poll(uint8_t id)
{
    EncoderSample *sample = SampleFor(id);
    if (!sample) return HAL_ERROR;
    uint16_t phase;
    HAL_StatusTypeDef status = ZDT_PollEncoder(id, &phase);
    if (status == HAL_BUSY) return status;
    /* 偶发一次读失败保留上一帧有效相位，由 PHASE_STALE_MS 判过期，
     * 避免总线干扰直接触发 axis_reference_lost。 */
    if (status == HAL_OK)
    {
        sample->valid = true;
        sample->phase = phase;
        sample->updatedMs = HAL_GetTick();
    }
    return status;
}

bool ArmEncoder_Get(uint8_t id, uint16_t *phase)
{
    const EncoderSample *sample = SampleFor(id);
    if (!sample || !phase || !sample->valid || HAL_GetTick() - sample->updatedMs >= PHASE_STALE_MS)
        return false;
    *phase = sample->phase;
    return true;
}

void ArmEncoder_SetReference(uint8_t id, int64_t offset)
{
    EncoderSample *sample = SampleFor(id);
    if (!sample) return;
    sample->offset = offset;
    sample->referenced = true;
    if (id == ROBOT_X_ID) xPhaseOffset = 0;
}

void ArmEncoder_SetXReference(int64_t offset, uint16_t phaseOffset)
{
    x.offset = offset;
    x.referenced = true;
    xPhaseOffset = phaseOffset;
}

void ArmEncoder_ClearReference(uint8_t id)
{
    EncoderSample *sample = SampleFor(id);
    if (sample) sample->referenced = false;
    if (id == ROBOT_X_ID) xPhaseOffset = 0;
}

bool ArmEncoder_HasReference(uint8_t id)
{
    const EncoderSample *sample = SampleFor(id);
    return sample && sample->referenced;
}

bool ArmEncoder_UnwrappedPosition(uint8_t id, int64_t counts, int32_t *position)
{
    const EncoderSample *sample = SampleFor(id);
    if (!sample || !sample->referenced) return false;
    int64_t pos = counts + sample->offset;
    if (pos < INT32_MIN || pos > INT32_MAX) return false;
    if (position) *position = (int32_t)pos;
    return true;
}

bool ArmEncoder_ReferenceMatches(uint8_t id, int64_t counts, int32_t position)
{
    const EncoderSample *sample = SampleFor(id);
    if (!sample || !sample->referenced) return false;
    int64_t pos = counts + sample->offset;
    uint16_t expectedPhase = id == ROBOT_X_ID
                           ? ArmXLogicalPhase((uint16_t)((uint32_t)position & 0xFFFFu))
                           : (uint16_t)((uint32_t)position & 0xFFFFu);
    if (!ArmPhaseMatches(pos, expectedPhase, ARM_POINT_TOL))
        return false;
    if (ArmPositionAllowed(id, pos, 0)) return true;
    if (id != ROBOT_X_ID) return false;
    /* X 轴硬限位标定后停在内/外端时，位置会越过固定软限位约 2~3 mm。 */
    const int64_t hardMargin = ARM_X_HARD_MARGIN;
    return pos >= (int64_t)ArmTravelMin(id) - hardMargin &&
           pos <= (int64_t)ArmTravelMax(id) + hardMargin;
}

bool ArmEncoder_CoordinateAt(const ArmAxis *axis, int32_t position, float *mm)
{
    if (!axis || !mm) return false;
    const EncoderSample *sample = SampleFor(axis->address);
    if (!sample || !sample->referenced ||
        !ArmPositionAllowed(axis->address, position, ARM_LIMIT_MARGIN)) return false;
    KinScale scale = {axis->mmPerRev, axis->zeroMm};
    float motorMm = Kin_AxisMm(scale, position - sample->offset, ZDT_POSITION_COUNTS_PER_REV);
    *mm = ArmMeasuredCoordinate(axis->address, motorMm);
#if ARM_ENABLE_SOFT_LIMITS
    return *mm >= axis->minMm && *mm <= axis->maxMm;
#else
    return isfinite(*mm);
#endif
}

bool ArmEncoder_Coordinate(const ArmAxis *axis, uint16_t phase, float *mm)
{
    if (!axis || !mm) return false;
    const EncoderSample *sample = SampleFor(axis->address);
    int32_t position;
    if (!sample || !sample->referenced || !ArmPhasePosition(axis->address, phase, &position) ||
        !ArmPositionAllowed(axis->address, position, ARM_LIMIT_MARGIN)) return false;
    KinScale scale = {axis->mmPerRev, axis->zeroMm};
    float motorMm = Kin_AxisMm(scale, position - sample->offset, ZDT_POSITION_COUNTS_PER_REV);
    *mm = ArmMeasuredCoordinate(axis->address, motorMm);
#if ARM_ENABLE_SOFT_LIMITS
    return *mm >= axis->minMm && *mm <= axis->maxMm;
#else
    return isfinite(*mm);
#endif
}

/* 0x36 的零点由驱动器决定。跨零后也用标定配对关系核查目标及脉冲取整。 */
bool ArmEncoder_Pulses(uint8_t id, float counts, int32_t *pulses)
{
    const EncoderSample *sample = SampleFor(id);
    double value = counts;
    if (!sample || !sample->referenced || !isfinite(value) || fabs(value) > UINT32_MAX)
        return false;
    double countsPerPulse = (double)ZDT_POSITION_COUNTS_PER_REV / ZDT_PULSES_PER_REVOLUTION;
    int32_t n = (int32_t)lround(value / countsPerPulse);
#if ARM_ENABLE_SOFT_LIMITS
    double lower = ArmTravelMin(id) + ARM_LIMIT_MARGIN;
    double upper = ArmTravelMax(id) - ARM_LIMIT_MARGIN;
    double position = value + sample->offset;
    if (position < lower || position > upper) return false;
    if (n * countsPerPulse + sample->offset < lower) ++n;
    if (n * countsPerPulse + sample->offset > upper) --n;
#endif
    if (pulses) *pulses = n;
    return true;
}
