#ifndef ARM_TRAVEL_H
#define ARM_TRAVEL_H

#include "robot_config.h"
#include "arm_config.h"
#include "kinematics.h"
#include "zdt_stepper.h"

/* 夹持中心的回转半径 r 和电机驱动的沿齿条坐标 s 之间满足 r² = s² + b²。 */
static inline float ArmMotorCoordinate(uint8_t id, float mm)
{
    if (id == ROBOT_X_ID) return Kin_Projection(mm, GEO_TIP_SIDE_MM);
    return id == ROBOT_Z_ID ? mm : NAN;
}

/* X 轴齿轮重装后 0x31 原始相位与逻辑坐标相位会相差一个固定偏移：
 * 逻辑相位 = 原始相位 + xPhaseOffset。由 X 内端硬限位标定/回零更新。 */
extern uint16_t xPhaseOffset;
static inline uint16_t ArmXLogicalPhase(uint16_t rawPhase)
{
    return (uint16_t)(rawPhase + xPhaseOffset);
}
static inline uint16_t ArmXRawPhase(uint16_t logicalPhase)
{
    return (uint16_t)(logicalPhase - xPhaseOffset);
}

static inline float ArmMeasuredCoordinate(uint8_t id, float motorMm)
{
    if (id == ROBOT_X_ID) return motorMm > 0 ? hypotf(motorMm, GEO_TIP_SIDE_MM) : NAN;
    return id == ROBOT_Z_ID ? motorMm : NAN;
}

static inline int32_t ArmTravelMin(uint8_t id)
{
    if (id == ROBOT_X_ID) return ARM_X_MIN_POS;
    if (id == ROBOT_Z_ID) return ARM_Z_MIN_POS;
    return 0;
}

static inline int32_t ArmTravelMax(uint8_t id)
{
    if (id == ROBOT_X_ID) return ARM_X_MAX_POS;
    if (id == ROBOT_Z_ID) return ARM_Z_MAX_POS;
    return 0;
}

static inline int32_t ArmDropPosition(uint8_t id)
{
    if (id == ROBOT_X_ID) return ARM_DROP_X_POS;
    if (id == ROBOT_Z_ID) return ARM_DROP_Z_POS;
    return 0;
}

static inline bool ArmPhaseMatches(int64_t position, uint16_t phase, int tolerance)
{
    uint16_t wrapped = (uint16_t)((uint64_t)position & 0xFFFFu);
    uint16_t diff = wrapped - phase;
    return diff <= (uint16_t)tolerance ||
           diff >= ZDT_POSITION_COUNTS_PER_REV - (uint16_t)tolerance;
}

static inline int ArmTravelDirection(uint8_t id)
{
    if (id == ROBOT_X_ID) return -1;
    if (id == ROBOT_Z_ID) return 1;
    return 0;
}

/* 当前停靠位置的软下限余量：Z 轴断电会落到机械底限位，需要更大停靠余量。 */
static inline int32_t ArmParkMargin(uint8_t id)
{
    return id == ROBOT_Z_ID ? ARM_Z_PARK_MARGIN : ARM_LIMIT_MARGIN;
}

static inline bool ArmPositionAllowed(uint8_t id, int64_t position, int32_t margin)
{
    int32_t lower = ArmTravelMin(id);
    if (!lower) return false;
#if ARM_ENABLE_SOFT_LIMITS
    /* 当前停靠位置可在软下限下方留一个余量，运动目标仍按完整余量限制。 */
    if (margin == 0 && position >= (int64_t)lower - ArmParkMargin(id))
        return position <= ArmTravelMax(id);
    return position >= lower + margin && position <= ArmTravelMax(id) - margin;
#else
    (void)position;
    (void)margin;
    return true;
#endif
}

/* 展开多圈后，将单圈 0x31 值映射到与当前参考最接近的合法圈次。
 * 若没有参考圈次，Z 仅在 [0..ARM_Z_TOP_PHASE] 映射到顶圈，其余映射到中间圈。 */
static inline bool ArmPhasePosition(uint8_t id, int32_t phase, int32_t *position)
{
    if (phase < 0 || phase >= (int32_t)ZDT_POSITION_COUNTS_PER_REV) return false;
    int32_t expanded = phase;
    if (id == ROBOT_Z_ID)
    {
        expanded += (int32_t)ZDT_POSITION_COUNTS_PER_REV;
        if (phase <= ARM_Z_TOP_PHASE)
            expanded += (int32_t)ZDT_POSITION_COUNTS_PER_REV;
    }
    else if (id == ROBOT_X_ID)
    {
        expanded = ArmXLogicalPhase((uint16_t)phase);
        if (expanded <= ARM_X_RETRACT_PHASE)
            expanded += (int32_t)ZDT_POSITION_COUNTS_PER_REV;
    }
    if (!ArmPositionAllowed(id, expanded, 0)) return false;
    if (position) *position = expanded;
    return true;
}

static inline bool ArmPhaseTargetAllowed(uint8_t id, uint16_t phase)
{
    int32_t position;
    return ArmPhasePosition(id, phase, &position) &&
           ArmPositionAllowed(id, position, ARM_LIMIT_MARGIN);
}

/* 上电配对：驱动器 0x36 零点在 Z 轴底部停靠处。
 * 结合 0x36 计数和 0x31 相位选出离底部端点最近的合法圈次。
 * 只接受底部停靠附近的圈次：若驱动器断电清零时 Z 没落到底（或主控在抬高姿态复位），
 * 同一相位还对应高 80 mm 的圈次，会把当前高度误认成低 80 mm，随后向 159 mm 抬升
 * 时顶到上机械限位。此时候选偏移远离 ARM_Z_MIN_POS，直接拒绝配对等人工降到底。
 * 机械底限位实测相位约 35041~35697，比 ARM_Z_MIN_POS 高约 3541~4197 计数；
 * 原容差 4096 会漏掉 35596 以上的底限位，导致“概率启动”失败。容差放到 5120
 * （覆盖到 36620，仍远小于相邻圈次 65536 的间隔）。 */
#define ARM_Z_CAD_PAIR_TOL 5120
static inline bool ArmCadPosition(uint8_t id, int32_t phase, int64_t counts, int32_t *position)
{
    if (id != ROBOT_Z_ID) return ArmPhasePosition(id, phase, position);
    if (phase < 0 || phase >= (int32_t)ZDT_POSITION_COUNTS_PER_REV) return false;
    int64_t zero = ((int64_t)phase - counts) % ZDT_POSITION_COUNTS_PER_REV;
    if (zero < 0) zero += ZDT_POSITION_COUNTS_PER_REV;
    int64_t lower = (int64_t)ARM_Z_MIN_POS - ArmParkMargin(ROBOT_Z_ID);
    int64_t upper = ArmTravelMax(id);
    int64_t chosen = 0;
    int64_t best = 0;
    bool found = false;
    for (int turn = -1; turn <= 2; ++turn)
    {
        int64_t offset = zero + (int64_t)turn * ZDT_POSITION_COUNTS_PER_REV;
        if (offset < lower || offset > upper) continue;
        int64_t distance = offset - ARM_Z_MIN_POS;
        if (distance < 0) distance = -distance;
        if (!found || distance < best)
        {
            chosen = offset;
            best = distance;
            found = true;
        }
    }
    if (!found || best > ARM_Z_CAD_PAIR_TOL) return false;
    int64_t pos = counts + chosen;
    if (!ArmPositionAllowed(id, pos, 0)) return false;
    if (position) *position = (int32_t)pos;
    return true;
}

/* 首步微调，长按分段快移，终点前留一段低速行程。 */
#define ARM_JOG_FINE_PULSES          8u
#define ARM_JOG_APPROACH_PULSES     64u
#define ARM_JOG_FAST_PULSES        256u
#define ARM_JOG_FINE_RPM            12u
#define ARM_JOG_APPROACH_RPM        24u
#define ARM_Z_JOG_RPM               48u
#define ARM_X_JOG_RPM               60u

/* 软限位余量内只允许往行程内退回。超出实测机械范围时锁止两向。 */
static inline uint32_t ArmRemainingPulses(uint8_t id, int32_t position, uint8_t direction)
{
    if (!ArmPositionAllowed(id, position, 0) || direction > ZDT_MOTOR_DIR_CCW) return 0;
#if ARM_ENABLE_SOFT_LIMITS
    int32_t room = direction == ZDT_MOTOR_DIR_CW
                 ? ArmTravelMax(id) - ARM_LIMIT_MARGIN - position
                 : position - ArmTravelMin(id) - ARM_LIMIT_MARGIN;
    if (room <= 0) return 0;
    return (uint32_t)room * ZDT_PULSES_PER_REVOLUTION / ZDT_POSITION_COUNTS_PER_REV;
#else
    (void)position;
    return ZDT_PULSES_PER_REVOLUTION;
#endif
}

static inline uint16_t ArmJogRpm(uint8_t id, uint16_t pulses)
{
    if (pulses <= ARM_JOG_FINE_PULSES) return ARM_JOG_FINE_RPM;
    if (pulses <= ARM_JOG_APPROACH_PULSES) return ARM_JOG_APPROACH_RPM;
    return id == ROBOT_Z_ID ? ARM_Z_JOG_RPM : ARM_X_JOG_RPM;
}

/* 通过实测三槽共用交接点的展开坐标，把 CAD 坐标换算到本次上电的 0x36 零点。 */
static inline bool ArmCadFit(ArmAxis *axis, int32_t position, int64_t counts)
{
    uint8_t id = axis->address;
    int32_t anchor = ArmDropPosition(id);
    if (!anchor || !ArmPositionAllowed(id, position, 0))
        return false;

    float anchorMm = ARM_TRAY_BASE_Z_MM + GEO_CAD_GRIP_ABOVE_BASE_MM;
    float scale = GEO_Z_MM_PER_REV;
    if (id == ROBOT_X_ID)
    {
        anchorMm = ArmMotorCoordinate(id, hypotf(GEO_CAD_SLOT1_F_MM, GEO_CAD_SLOT1_L_MM));
        scale = GEO_X_MM_PER_REV;
    }
    float perCount = scale / ZDT_POSITION_COUNTS_PER_REV;
    int32_t lower = ArmTravelMin(id) + ARM_LIMIT_MARGIN;
    int32_t upper = ArmTravelMax(id) - ARM_LIMIT_MARGIN;
    float a = ArmMeasuredCoordinate(id, anchorMm + (lower - anchor) * perCount);
    float b = ArmMeasuredCoordinate(id, anchorMm + (upper - anchor) * perCount);
    if (!isfinite(a) || !isfinite(b) || a == b) return false;

    axis->minMm = fminf(a, b);
    axis->maxMm = fmaxf(a, b);
    axis->mmPerRev = scale;
    axis->zeroMm = anchorMm + ((int64_t)position - anchor - counts) * perCount;
    return true;
}

#endif
