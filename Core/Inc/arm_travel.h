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

/* 本车示教区间已确认不跨过单圈编码器的 0。 */
static inline bool ArmPhaseAllowed(uint8_t id, int32_t phase)
{
    if (id == ROBOT_Z_ID) return phase >= ARM_PICK_Z && phase <= ARM_CARRY_Z;
    if (id == ROBOT_X_ID) return phase >= ARM_PICK_X && phase <= ARM_HOME_X;
    return false;
}

static inline bool CameraPoseAllowed(CameraPose pose)
{
    return ArmPhaseAllowed(ROBOT_X_ID, pose.x) && ArmPhaseAllowed(ROBOT_Z_ID, pose.z) &&
           pose.z >= ARM_CAMERA_MIN_Z && isfinite(pose.yawDeg) &&
           pose.yawDeg >= ARM_CAMERA_YAW_MIN && pose.yawDeg <= ARM_CAMERA_YAW_MAX;
}

/* 以下行程只供原有运动控制使用，前提是 Z 最低、X 全收时驱动器坐标为 0。
 * 小屏显示的 31 单圈原值不依赖这些端点，不能用来判定 Z 的圈数。
 * 正转使计数增加，故 X 伸出对应负数。与夹持点的毫米坐标独立。 */
#define ARM_Z_END_COUNTS        103701
#define ARM_X_END_COUNTS       (-64413)

/* 首步微调，长按分段快移，终点前留一段低速行程。 */
#define ARM_JOG_FINE_PULSES          8u
#define ARM_JOG_APPROACH_PULSES     64u
#define ARM_JOG_FAST_PULSES        256u
#define ARM_JOG_FINE_RPM            12u
#define ARM_JOG_APPROACH_RPM        24u
#define ARM_Z_JOG_RPM               48u
#define ARM_X_JOG_RPM               60u

static inline int32_t ArmEndCounts(uint8_t id)
{
    if (id == ROBOT_Z_ID) return ARM_Z_END_COUNTS;
    if (id == ROBOT_X_ID) return ARM_X_END_COUNTS;
    return 0;
}

/* 对当前方向的剩余计数向下取整，最后不足一个脉冲时停止。
 * 位于边界外侧时仅允许往行程内退回。 */
static inline uint32_t ArmRemainingPulses(uint8_t id, int64_t counts, uint8_t direction)
{
    int32_t end = ArmEndCounts(id);
    if (!end) return 0;
    int64_t room = direction == ZDT_MOTOR_DIR_CW
                 ? (end > 0 ? end : 0) - counts
                 : counts - (end < 0 ? end : 0);
    if (room <= 0) return 0;
    return (uint32_t)(room * ZDT_PULSES_PER_REVOLUTION / ZDT_POSITION_COUNTS_PER_REV);
}

static inline uint16_t ArmJogRpm(uint8_t id, uint16_t pulses)
{
    if (pulses <= ARM_JOG_FINE_PULSES) return ARM_JOG_FINE_RPM;
    if (pulses <= ARM_JOG_APPROACH_PULSES) return ARM_JOG_APPROACH_RPM;
    return id == ROBOT_Z_ID ? ARM_Z_JOG_RPM : ARM_X_JOG_RPM;
}

#endif
