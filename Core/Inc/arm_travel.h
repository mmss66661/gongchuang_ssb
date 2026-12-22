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

static inline float ArmMeasuredCoordinate(uint8_t id, float motorMm)
{
    if (id == ROBOT_X_ID) return motorMm > 0 ? hypotf(motorMm, GEO_TIP_SIDE_MM) : NAN;
    return id == ROBOT_Z_ID ? motorMm : NAN;
}

static inline int32_t ArmTravelMin(uint8_t id)
{
    if (id == ROBOT_X_ID) return ARM_X_EXTEND_PHASE;
    if (id == ROBOT_Z_ID) return ARM_Z_BOTTOM_PHASE;
    return 0;
}

static inline int32_t ArmTravelMax(uint8_t id)
{
    if (id == ROBOT_X_ID) return ARM_X_RETRACT_PHASE;
    if (id == ROBOT_Z_ID) return (int32_t)ZDT_POSITION_COUNTS_PER_REV + ARM_Z_TOP_PHASE;
    return 0;
}

static inline int ArmTravelDirection(uint8_t id)
{
    if (id == ROBOT_X_ID) return -1;
    if (id == ROBOT_Z_ID) return 1;
    return 0;
}

static inline bool ArmPositionAllowed(uint8_t id, int64_t position, int32_t margin)
{
    int32_t lower = ArmTravelMin(id);
    return lower && position >= lower + margin && position <= ArmTravelMax(id) - margin;
}

/* 在实测的不足一圈行程内，将 Z 高位一侧展开到 65536～73155。 */
static inline bool ArmPhasePosition(uint8_t id, int32_t phase, int32_t *position)
{
    if (phase < 0 || phase >= (int32_t)ZDT_POSITION_COUNTS_PER_REV) return false;
    if (id == ROBOT_Z_ID && phase <= ARM_Z_TOP_PHASE)
        phase += (int32_t)ZDT_POSITION_COUNTS_PER_REV;
    if (!ArmPositionAllowed(id, phase, 0)) return false;
    if (position) *position = phase;
    return true;
}

static inline bool ArmPhaseTargetAllowed(uint8_t id, uint16_t phase)
{
    int32_t position;
    return ArmPhasePosition(id, phase, &position) &&
           ArmPositionAllowed(id, position, ARM_LIMIT_MARGIN);
}

static inline bool CameraPoseAllowed(CameraPose pose)
{
    int32_t z;
    return ArmPhaseTargetAllowed(ROBOT_X_ID, pose.x) &&
           ArmPhasePosition(ROBOT_Z_ID, pose.z, &z) &&
           ArmPositionAllowed(ROBOT_Z_ID, z, ARM_LIMIT_MARGIN) && z >= ARM_CAMERA_MIN_Z &&
           isfinite(pose.yawDeg) && pose.yawDeg >= ARM_CAMERA_YAW_MIN &&
           pose.yawDeg <= ARM_CAMERA_YAW_MAX;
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
    int32_t room = direction == ZDT_MOTOR_DIR_CW
                 ? ArmTravelMax(id) - ARM_LIMIT_MARGIN - position
                 : position - ArmTravelMin(id) - ARM_LIMIT_MARGIN;
    if (room <= 0) return 0;
    return (uint32_t)room * ZDT_PULSES_PER_REVOLUTION / ZDT_POSITION_COUNTS_PER_REV;
}

static inline uint16_t ArmJogRpm(uint8_t id, uint16_t pulses)
{
    if (pulses <= ARM_JOG_FINE_PULSES) return ARM_JOG_FINE_RPM;
    if (pulses <= ARM_JOG_APPROACH_PULSES) return ARM_JOG_APPROACH_RPM;
    return id == ROBOT_Z_ID ? ARM_Z_JOG_RPM : ARM_X_JOG_RPM;
}

/* 通过旧首槽交接的 0x31 示教值，把 CAD 坐标换算到本次上电的 0x36 零点。 */
static inline bool ArmCadFit(ArmAxis *axis, int32_t position, int64_t counts)
{
    uint8_t id = axis->address;
    int32_t anchor;
    if (!ArmPositionAllowed(id, position, 0) ||
        !ArmPhasePosition(id, id == ROBOT_X_ID ? ARM_DROP_X : ARM_DROP_Z, &anchor))
        return false;

    float anchorMm = GEO_CAD_SLOT_FLOOR_MM + GEO_CAD_GRIP_ABOVE_BASE_MM;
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
