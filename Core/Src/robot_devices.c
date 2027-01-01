#include "robot_devices.h"
#include "arm_config.h"
#include <stdlib.h>
#include <string.h>
#include "arm_encoder.h"
#include "arm_travel.h"
#include "kinematics.h"
#include "damiao.h"
#include "servo.h"
#include "calibration_store.h"
#include "zdt_stepper.h"

#define DEG_TO_RAD 0.01745329252f
#define RAD_TO_DEG 57.29577951f
#define PLANE_X_STEP_COUNTS 1600
#define PLANE_YAW_STEP_DEG  3.0f
#define PLANE_YAW_SPAN_DEG  12.0f
#define PLANE_YAW_TOL_DEG   0.45f
#define PLANE_YAW_SPEED_DPS 8.0f
#define ARM_FINAL_SAMPLE_MS 30u
/* 从当前姿态直接抓取近处物料的判定范围：旧 look 位到转盘近侧物料只有几毫米/几度偏差。 */
#define LOCAL_SOURCE_RADIUS_MM 20.0f
#define LOCAL_SOURCE_HEIGHT_MM 20.0f
#define LOCAL_SOURCE_YAW_DEG   10.0f

typedef struct
{
    float radiusMm;
    float heightMm;
    float yawDeg;
    float motorRad;
} ArmPose;

typedef enum
{
    CHECK_AXIS, READ_AXIS, ENABLE_AXIS, COMMAND_AXIS, WAIT_AXIS, VERIFY_AXIS,
    READ_AXIS_ENCODER, VERIFY_AXIS_ENCODER
} AxisPhase;

static struct
{
    ArmPose source, dest;
    CameraPose camera;
    bool plane, openOnly, holding;
    int32_t startPhase, lastPosition;
    int32_t zPosition;
    bool zPositionValid;
    uint8_t stepDirection;
    int64_t axisCounts;
    uint16_t pulses;
    unsigned settled, verified;
    bool active, yawEnabled, targetSent, servoWaiting;
    bool localLook;
    bool localSource;
    bool axisCommanded;
    bool servosStarted;
    float yawTarget, planeStartYaw;
    uint32_t lastCommandMs, enableMs, lastSequence;
    unsigned stableFrames, step;
    AxisPhase phase;
    float commandBias;
    uint8_t corrections;
    uint32_t waitMs;
    bool refRetry;
} arm;

static struct
{
    bool valid;
    bool waiting, returning;
    uint8_t enabling, attempted;
    uint32_t startedMs;
    CameraPose pose;
} observation;

static float YawSpeed(void)
{
    if (arm.plane) return PLANE_YAW_SPEED_DPS * DEG_TO_RAD;
    float speed = observation.returning ? ARM_LOOK_YAW_SPEED_DPS : ARM_YAW_SPEED_DPS;
    return speed * DEG_TO_RAD * fabsf(ARM_YAW_RATIO);
}

static bool InRange(float value, float min, float max)
{
    return isfinite(value) && value >= min && value <= max;
}

static float YawFeedbackDegMod(float deg)
{
    float a = fmodf(deg, 360.0f);
    return a < 0.0f ? a + 360.0f : a;
}

/* 达妙反馈角模 360° 不能落在元件区 (310°,360°)∪[0°,15°]（即只允许 15°~310° 开区间）。 */
static bool YawForbidden(float feedbackDeg)
{
    float a = YawFeedbackDegMod(feedbackDeg);
    return !(a > ARM_YAW_SAFE_MIN_DEG && a < ARM_YAW_SAFE_MAX_DEG);
}

/* 电机从 fromDeg 线性转到 toDeg 的路径是否穿过元件区。当前角已在元件区时
 * 只要求目标安全，允许朝外退出。 */
static bool YawPathBlocked(float fromDeg, float toDeg)
{
    if (YawForbidden(toDeg)) return true;
    if (YawForbidden(fromDeg)) return false;
    float lo = fminf(fromDeg, toDeg);
    float hi = fmaxf(fromDeg, toDeg);
    if (hi - lo >= 360.0f) return true;
    int first = (int)floorf(lo / 360.0f) - 1;
    int last = (int)ceilf(hi / 360.0f) + 1;
    for (int k = first; k <= last; ++k)
    {
        float lower = 360.0f * (float)k + ARM_YAW_SAFE_MAX_DEG;          /* 310°+360k */
        float upper = 360.0f * (float)(k + 1) + ARM_YAW_SAFE_MIN_DEG;    /* 375°+360k */
        if (hi >= lower && lo <= upper) return true;
    }
    return false;
}

/* 在达妙 PMAX 范围 [loDeg, hiDeg] 内枚举与 angleDeg 相差 360° 的等效角，
 * 过滤落在元件区的目标与穿过元件区的路径，选离 previousDeg 最近的等价角。 */
static bool ChooseYawBranch(float angleDeg, float previousDeg, float loDeg,
                            float hiDeg, float *chosenDeg)
{
    if (!chosenDeg || !isfinite(angleDeg) || !isfinite(previousDeg) ||
        !isfinite(loDeg) || !isfinite(hiDeg) || loDeg > hiDeg) return false;
    int first = (int)ceilf((loDeg - angleDeg) / 360.0f);
    int last = (int)floorf((hiDeg - angleDeg) / 360.0f);
    bool found = false;
    float best = 0.0f, bestDistance = 0.0f;
    for (int k = first; k <= last; ++k)
    {
        float candidate = angleDeg + 360.0f * (float)k;
        if (YawPathBlocked(previousDeg, candidate)) continue;
        float distance = fabsf(candidate - previousDeg);
        if (!found || distance < bestDistance)
        {
            found = true;
            best = candidate;
            bestDistance = distance;
        }
    }
    if (found) *chosenDeg = best;
    return found;
}

static bool AxisCalibrated(const ArmAxis *axis)
{
    return isfinite(axis->mmPerRev) && axis->mmPerRev * ArmTravelDirection(axis->address) > 0 &&
           ArmEncoder_HasReference(axis->address) &&
           isfinite(axis->zeroMm) &&
           isfinite(axis->minMm) && isfinite(axis->maxMm) && axis->minMm < axis->maxMm &&
           axis->rpm > 0;
}

/* 先检查毫米坐标换出的编码器目标。超程的任务不允许靠截短目标来执行。
 * 合法端点换算成整数脉冲后还要向内取整，以免四舍五入越界。 */
static bool AxisPulses(const ArmAxis *axis, float mm, int32_t *result)
{
    KinScale scale = {axis->mmPerRev, axis->zeroMm};
    float counts = Kin_AxisCounts(scale, ArmMotorCoordinate(axis->address, mm),
                                  ZDT_POSITION_COUNTS_PER_REV);
    return ArmEncoder_Pulses(axis->address, counts, result);
}

static bool ReadArmPosition(uint8_t id, int32_t *position)
{
    uint16_t phase;
    return ArmEncoder_Get(id, &phase) && ArmPhasePosition(id, phase, position);
}

static bool NearArmPhase(uint8_t id, uint16_t actual, uint16_t target, int tolerance)
{
    int32_t measuredPosition, targetPosition;
    return ArmPhasePosition(id, actual, &measuredPosition) &&
           ArmPhasePosition(id, target, &targetPosition) &&
           abs(measuredPosition - targetPosition) <= tolerance;
}

/* 平面调试只读取 Z，并要求 Z 已使能且停在自己的目标位置。 */
static const char *ReadArmFeedback(CameraPose *pose)
{
    DmFeedback dm = DM_Read();
    if (!dm.angleValid || !dm.positionMode || dm.state > 1 || !(dm.maxRad > 0))
        return "yaw_feedback";
    pose->yawDeg = dm.positionRad * RAD_TO_DEG;
    if (!isfinite(pose->yawDeg) || fabsf(dm.positionRad) > dm.maxRad)
        return "yaw_out_of_range";
    ZDT_Feedback x = ZDT_GetFeedback(ROBOT_X_ID), z = ZDT_GetFeedback(ROBOT_Z_ID);
    if (!x.online || !z.online || !ArmEncoder_Get(ROBOT_X_ID, &pose->x) ||
        !ArmEncoder_Get(ROBOT_Z_ID, &pose->z))
        return "plane_no_feedback";
    if ((x.flags | z.flags) & ZDT_STATUS_STALL_PROTECTION) return "axis_stall";
    if (!(x.flags & ZDT_STATUS_ENABLED)) return "x_disabled";
    if (!(z.flags & ZDT_STATUS_ENABLED)) return "z_disabled";
    if (!(z.flags & ZDT_STATUS_AT_TARGET)) return "z_not_stationary";
    return NULL;
}

static bool PlanePoseInRange(CameraPose pose)
{
    return ArmPhasePosition(ROBOT_X_ID, pose.x, NULL) &&
           ArmPhasePosition(ROBOT_Z_ID, pose.z, NULL);
}

static const char *ReadPlanePose(CameraPose *pose)
{
    const char *error = ReadArmFeedback(pose);
    if (error) return error;
    return PlanePoseInRange(*pose) ? NULL : "axis_out_of_range";
}

const char *Operator_PlaneFeedback(uint16_t *x, uint16_t *z, int32_t *yawMilliDeg)
{
    CameraPose pose;
    const char *error = ReadArmFeedback(&pose);
    if (error) return error;
    *x = pose.x;
    *z = pose.z;
    *yawMilliDeg = (int32_t)lroundf(pose.yawDeg * 1000.0f);
    return PlanePoseInRange(pose) ? NULL : "axis_out_of_range";
}

static bool RawPhaseWithin(uint16_t a, uint16_t b, int tolerance)
{
    uint16_t difference = a - b;
    return difference <= (uint16_t)tolerance ||
           difference >= ZDT_POSITION_COUNTS_PER_REV - (uint16_t)tolerance;
}

static bool RawPhaseNear(uint16_t a, uint16_t b)
{
    return RawPhaseWithin(a, b, ARM_POINT_TOL);
}

/* 机械端点约束移动。原位张爪只核对姿态保持静止，执行期间不给轴发送控制指令。 */
static const char *CheckStillOpen(CameraPose target)
{
    CameraPose current;
    const char *error = ReadArmFeedback(&current);
    if (error) return error;
    if (!(ZDT_GetFeedback(ROBOT_X_ID).flags & ZDT_STATUS_AT_TARGET) ||
        !RawPhaseNear(current.x, target.x) || !RawPhaseNear(current.z, target.z) ||
        fabsf(current.yawDeg - target.yawDeg) > PLANE_YAW_TOL_DEG)
        return "arm_not_stationary";
    return NULL;
}

static bool AtObservation(CameraPose current)
{
    CameraPose prior = observation.pose;
    return RawPhaseWithin(current.x, prior.x, ARM_LOOK_TOL) &&
           RawPhaseWithin(current.z, prior.z, ARM_LOOK_TOL) &&
           fabsf(remainderf(current.yawDeg - prior.yawDeg, 360.0f)) <= ARM_YAW_TOL_DEG;
}

static const char *ReadObservation(CameraPose *current)
{
    const char *error = ReadPlanePose(current);
    if (error) return error;
    if (!(ZDT_GetFeedback(ROBOT_X_ID).flags & ZDT_STATUS_AT_TARGET))
        return "x_not_stationary";
    if (!Operator_Calibrated()) return "arm_uncalibrated";
    return NULL;
}

bool Operator_LookReady(void)
{
    CameraPose current;
    return !ReadObservation(&current) && (!observation.valid || AtObservation(current));
}
bool Operator_WaitingForLook(void) { return observation.waiting; }
void Operator_ResetLook(void) { observation.valid = false; }

static bool PlaneAligned(CameraPose current, CameraPose target)
{
    return NearArmPhase(ROBOT_X_ID, current.x, target.x, ARM_POINT_TOL) &&
           NearArmPhase(ROBOT_Z_ID, current.z, target.z, ARM_POINT_TOL) &&
           fabsf(current.yawDeg - target.yawDeg) <= PLANE_YAW_TOL_DEG;
}

static const char *PreparePlane(const Transfer *job)
{
    CameraPose target = {.x=(uint16_t)job->x, .z=(uint16_t)job->baseZ, .yawDeg=job->y};
    /* 57 原位张爪、58 原位夹紧：只在静止且姿态与给定值一致时动夹爪舵机，
     * 不改变 X/Z/达妙位置。先发机构 5 的 stop 清掉保持状态（与 57 张爪一致）。 */
    if ((job->code == OP_PLANE_OPEN || job->code == OP_PLANE_CLOSE) && !arm.holding)
    {
        const char *error = CheckStillOpen(target);
        if (error) return error;
        ServoPoint grip = job->code == OP_PLANE_CLOSE ? GRIP_CLOSE : GRIP_OPEN;
        if (!Servo_InRange(SERVO_GRIP, CalibrationStore_GetAngle(grip)))
            return "gripper_uncalibrated";
        arm.camera = target;
        arm.openOnly = true;
        arm.active = true;
        arm.servoWaiting = false;
        return NULL;
    }
    if (job->code == OP_PLANE_CLOSE) return "plane_busy";
    CameraPose current;
    const char *error = ReadPlanePose(&current);
    if (error) return error;
    float startYaw = arm.plane && arm.holding ? arm.planeStartYaw : current.yawDeg;
    if (!NearArmPhase(ROBOT_Z_ID, current.z, target.z, ARM_POINT_TOL))
        return "z_hold_mismatch";
    if (!ArmPhaseTargetAllowed(ROBOT_X_ID, target.x) ||
        YawPathBlocked(startYaw, target.yawDeg) ||
        !InRange(target.yawDeg, startYaw - PLANE_YAW_SPAN_DEG, startYaw + PLANE_YAW_SPAN_DEG) ||
        fabsf(target.yawDeg * DEG_TO_RAD) > DM_Read().maxRad)
        return "plane_out_of_range";
    if (job->code == OP_PLANE_OPEN)
    {
        if (!arm.plane || !arm.holding || !PlaneAligned(current, target) ||
            !PlaneAligned(arm.camera, target))
            return "plane_not_aligned";
        if (!Servo_InRange(SERVO_GRIP, CalibrationStore_GetAngle(GRIP_OPEN)))
            return "gripper_uncalibrated";
    }
    else if (!NearArmPhase(ROBOT_X_ID, current.x, target.x, PLANE_X_STEP_COUNTS) ||
             fabsf(target.yawDeg - current.yawDeg) > PLANE_YAW_STEP_DEG)
        return "plane_step_range";

    arm.camera = target;
    arm.planeStartYaw = startYaw;
    arm.plane = true;
    arm.holding = false;
    arm.active = true;
    arm.servoWaiting = false;
    arm.phase = CHECK_AXIS;
    arm.step = arm.verified = arm.settled = arm.stableFrames = 0;
    return NULL;
}

static bool Solve(ArmPoint point, ArmPose *pose, float previousDeg, float maxRad, bool tool)
{
    KinJoints q;
    if (!Kin_ArmInverse((KinPoint){point.xMm, point.yMm, point.baseZmm},
                        GEO_TIP_SIDE_MM, tool ? 0.0f : ARM_GRIP_OFFSET_MM, &q)) return false;
    /* 机构可整圈回转。从驱动器 PMAX 内选等效角，目标与路径都要避开元件区。 */
    float limitDeg = maxRad * RAD_TO_DEG;
    float feedbackDeg = ARM_YAW_ZERO_DEG + q.yawDeg * ARM_YAW_RATIO;
    float previousFeedback = ARM_YAW_ZERO_DEG + previousDeg * ARM_YAW_RATIO;
    float chosen;
    if (!ChooseYawBranch(feedbackDeg, previousFeedback, -limitDeg, limitDeg, &chosen))
        return false;
    pose->yawDeg = (chosen - ARM_YAW_ZERO_DEG) / ARM_YAW_RATIO;
    pose->radiusMm = hypotf(point.xMm, point.yMm);
    pose->heightMm = q.heightMm;
    pose->motorRad = chosen * DEG_TO_RAD;
    return pose->radiusMm > 0 &&
#if ARM_ENABLE_SOFT_LIMITS
           InRange(pose->radiusMm, reach.minMm, reach.maxMm) &&
           InRange(pose->heightMm, lift.minMm, tool ? lift.maxMm : ARM_CLEAR_Z_MM) &&
#else
           ((void)tool, true) &&
#endif
           AxisPulses(&reach, pose->radiusMm, NULL) &&
           AxisPulses(&lift, pose->heightMm, NULL) &&
           InRange(pose->motorRad, -maxRad, maxRad);
}

static bool GeometryReady(void)
{
    if (!AxisCalibrated(&lift) || !AxisCalibrated(&reach) ||
        !isfinite(ARM_YAW_ZERO_DEG) ||
        !isfinite(ARM_YAW_RATIO) || ARM_YAW_RATIO == 0 ||
        !InRange(ARM_CLEAR_Z_MM, lift.minMm, lift.maxMm) ||
        !InRange(ARM_PARK_RADIUS_MM, reach.minMm, reach.maxMm))
        return false;
    return true;
}

bool Operator_Calibrated(void)
{
    return GeometryReady() && isfinite(ARM_GRIP_OFFSET_MM) &&
           isfinite(trayPoint.xMm) && isfinite(trayPoint.yMm) && isfinite(trayPoint.baseZmm);
}

bool Operator_Holding(void) { return arm.holding; }

static void StartMotion(void)
{
    arm.plane = false;
    arm.holding = false;
    arm.localLook = false;
    arm.localSource = false;
    arm.axisCommanded = false;
    arm.servosStarted = false;
    arm.verified = arm.settled = arm.stableFrames = 0;
    arm.active = true;
    arm.servoWaiting = false;
    arm.phase = CHECK_AXIS;
    arm.step = 0;
}

const char *Operator_Prepare(const Transfer *job)
{
    if (job->code >= OP_PLANE_ALIGN) return PreparePlane(job);
    if (job->look)
    {
        observation.waiting = true;
        observation.enabling = observation.attempted = 0;
        observation.startedMs = HAL_GetTick();
        return NULL;
    }
    bool tool = job->code == OP_MOVE;
    if (!(tool ? GeometryReady() : Operator_Calibrated())) return "arm_uncalibrated";
    if (!tool && job->slot > TRAY_THIRD - TRAY_FIRST) return "invalid_slot";
    if (!tool && !CalibrationStore_GripReady()) return "gripper_uncalibrated";
    for (unsigned i = TRAY_FIRST; !tool && i <= TRAY_THIRD; ++i)
    {
        uint16_t angle = CalibrationStore_GetAngle((ServoPoint)i);
        if (!Servo_InRange(SERVO_TRAY, angle)) return "tray_uncalibrated";
        for (unsigned j = TRAY_FIRST; j < i; ++j)
            if (angle == CalibrationStore_GetAngle((ServoPoint)j)) return "tray_duplicate";
    }
    DmFeedback dm = DM_Read();
    if (!dm.angleValid || !isfinite(dm.positionRad) || !(dm.maxRad > 0)) return "yaw_no_feedback";
    if (!dm.positionMode) return "yaw_mode";
    if (dm.state > 1) return "yaw_fault";
    if (!ReadArmPosition(ROBOT_X_ID, NULL) || !ReadArmPosition(ROBOT_Z_ID, NULL))
        return "axis_out_of_range";
    float current = (dm.positionRad * RAD_TO_DEG - ARM_YAW_ZERO_DEG) / ARM_YAW_RATIO;
    if (!InRange(dm.positionRad, -dm.maxRad, dm.maxRad)) return "yaw_out_of_range";
    ArmPoint external = {job->x * 1000.0f, job->y * 1000.0f, job->baseZ * 1000.0f};
    ArmPoint slot = trayPoint;
    if (!AxisPulses(&lift, ARM_CLEAR_Z_MM, NULL) ||
        !AxisPulses(&reach, ARM_PARK_RADIUS_MM, NULL)) return "target_out_of_range";
    if (tool)
    {
        if (!Solve(external, &arm.dest, current, dm.maxRad, true)) return "target_out_of_range";
    }
    else if (!Solve(job->loading ? external : slot, &arm.source, current, dm.maxRad, false) ||
             !Solve(job->loading ? slot : external, &arm.dest, arm.source.yawDeg, dm.maxRad, false))
        return "target_out_of_range";
    StartMotion();
    return NULL;
}

static HAL_StatusTypeDef Fail(const char **reason, const char *message)
{
    *reason = message;
    return HAL_ERROR;
}

/* 到位标志可能仍属于上一条指令，必须复读实际位置。 */
static HAL_StatusTypeDef AxisMove(const ArmAxis *axis, float target, const char **reason)
{
    uint8_t flags;
    HAL_StatusTypeDef status;
    switch (arm.phase)
    {
        case CHECK_AXIS:
        case WAIT_AXIS:
            status = ZDT_PollFlags(axis->address, &flags);
            if (status != HAL_OK) break;
            if (flags & ZDT_STATUS_STALL_PROTECTION)
                return Fail(reason, "axis_stall");
            if (arm.phase == CHECK_AXIS)
            {
                arm.commandBias = 0.0f;
                arm.corrections = 0;
                arm.verified = 0;
                arm.refRetry = false;
                if (!(flags & ZDT_STATUS_ENABLED)) arm.phase = ENABLE_AXIS;
                else arm.phase = READ_AXIS;
            }
            else if (!(flags & ZDT_STATUS_ENABLED)) return Fail(reason, "axis_disabled");
            else if (flags & ZDT_STATUS_AT_TARGET)
            {
                bool finalSettle = observation.returning &&
                                   ((arm.localLook && arm.step == 0u) ||
                                    (!arm.localLook && arm.step == 4u));
                if (!finalSettle || HAL_GetTick() - arm.waitMs >= ARM_FINAL_SAMPLE_MS)
                    arm.phase = VERIFY_AXIS;
            }
            else if (HAL_GetTick() - arm.waitMs >= 50u) arm.phase = VERIFY_AXIS;
            break;
        case ENABLE_AXIS:
            status = ZDT_PollEnable(axis->address);
            if (status == HAL_OK) arm.phase = READ_AXIS;
            break;
        case READ_AXIS:
        case VERIFY_AXIS:
            status = ZDT_PollPosition(axis->address, &arm.axisCounts);
            if (status == HAL_OK)
                arm.phase = arm.phase == READ_AXIS ? READ_AXIS_ENCODER : VERIFY_AXIS_ENCODER;
            break;
        case READ_AXIS_ENCODER:
        case VERIFY_AXIS_ENCODER:
        {
            status = ArmEncoder_Poll(axis->address);
            if (status != HAL_OK) break;
            uint16_t phase;
            int32_t position;
            if (!ArmEncoder_Get(axis->address, &phase) ||
                !ArmEncoder_UnwrappedPosition(axis->address, arm.axisCounts, &position) ||
                !ArmEncoder_ReferenceMatches(axis->address, arm.axisCounts, phase))
            {
                /* 到位标志可能早于电机停稳。0x36 与 0x31 采样之间仍在移动时，
                 * 回 VERIFY_AXIS 正常重读 0x36 再核对；位置不变才判基准丢失。 */
                if (arm.phase == VERIFY_AXIS_ENCODER)
                {
                    if (!arm.refRetry || abs(position - arm.lastPosition) > ARM_POINT_TOL)
                    {
                        arm.refRetry = true;
                        arm.lastPosition = position;
                        arm.phase = VERIFY_AXIS;
                        break;
                    }
                }
                ArmEncoder_ClearReference(axis->address);
                return Fail(reason, "axis_reference_lost");
            }
            arm.refRetry = false;
            if (axis->address == ROBOT_Z_ID)
            {
                arm.zPosition = position;
                arm.zPositionValid = true;
            }
            KinScale scale = {axis->mmPerRev, axis->zeroMm};
            float motorMm = Kin_AxisMm(scale, arm.axisCounts, ZDT_POSITION_COUNTS_PER_REV);
            float measured = ArmMeasuredCoordinate(axis->address, motorMm);
#if ARM_ENABLE_SOFT_LIMITS
            float lowerMm = axis->minMm - ARM_AXIS_TOL_MM;
            /* Z 上电可能停在机械底限位，停靠区比运动软下限额外低 ARM_Z_PARK_MARGIN。 */
            if (axis->address == ROBOT_Z_ID)
                lowerMm -= fabsf(axis->mmPerRev) *
                           (ARM_Z_PARK_MARGIN + ARM_LIMIT_MARGIN) / ZDT_POSITION_COUNTS_PER_REV;
            if (!InRange(measured, lowerMm, axis->maxMm + ARM_AXIS_TOL_MM))
                return Fail(reason, "axis_out_of_range");
#endif
            /* 仅最终拍照姿态使用 64 计数精度；抬升/收臂等中间步骤沿用 0.5 mm。 */
            bool finalPose = observation.returning &&
                             (arm.localLook ? arm.step < 2u : (arm.step == 3u || arm.step == 4u));
            float tolerance = finalPose ?
                fabsf(axis->mmPerRev) * ARM_POINT_TOL / ZDT_POSITION_COUNTS_PER_REV : ARM_AXIS_TOL_MM;
            /* 抬升到避障高度后 TurnTo 会按 ARM_Z_CLEAR_POS-64 联锁；0.5 mm 中间
             * 容差可能低于该阈值，所以抬升步骤还要保证真正越过避障下限。 */
            float clearFloorMm = 0.0f;
            bool needsClear = axis->address == ROBOT_Z_ID &&
                              target >= ARM_CLEAR_Z_MM - 0.01f;
            if (needsClear &&
                !ArmEncoder_CoordinateAt(axis, ARM_Z_CLEAR_POS - ARM_POINT_TOL, &clearFloorMm))
                return Fail(reason, "axis_out_of_range");
            bool reached = fabsf(measured - target) <= tolerance &&
                           (!needsClear || measured >= clearFloorMm);
            if (arm.phase == READ_AXIS_ENCODER)
            {
                if (reached)
                {
                    arm.phase = CHECK_AXIS;
                    return HAL_OK;
                }
                arm.phase = COMMAND_AXIS;
                break;
            }
            int32_t stableTol = ARM_POINT_TOL / 4;
            uint32_t now = HAL_GetTick();
            bool finalSettle = finalPose && axis->address == ROBOT_Z_ID;
            if (!finalSettle)
            {
                if (reached)
                {
                    arm.phase = CHECK_AXIS;
                    return HAL_OK;
                }
                if (!finalPose)
                {
                    /* 中间步骤按残差闭环修正驱动器上行到位偏差。 */
                    if (arm.verified == 0 || abs(position - arm.lastPosition) > stableTol)
                    {
                        arm.lastPosition = position;
                        arm.verified = 1;
                        arm.phase = WAIT_AXIS;
                        arm.waitMs = now;
                        break;
                    }
                    arm.lastPosition = position;
                    if (++arm.verified < 2u)
                    {
                        arm.phase = WAIT_AXIS;
                        arm.waitMs = now;
                        break;
                    }
                    arm.verified = 0;
                    float residual = target - measured;
                    if (arm.corrections < 4u)
                    {
                        arm.commandBias += residual;
                        arm.corrections++;
                        arm.phase = COMMAND_AXIS;
                        break;
                    }
                }
                arm.phase = WAIT_AXIS;
                arm.waitMs = now;
                break;
            }
            /* 最终拍照姿态：Z 轴刚到位时会短暂回弹，必须等连续多次新鲜
             * 采样保持稳定且落在容差内才能确认，避免把瞬时经过目标当成到位。 */
            if (arm.verified == 0 || abs(position - arm.lastPosition) > stableTol)
            {
                arm.lastPosition = position;
                arm.verified = 1;
                arm.phase = WAIT_AXIS;
                arm.waitMs = now;
                break;
            }
            arm.lastPosition = position;
            if (++arm.verified < 3u)
            {
                arm.phase = WAIT_AXIS;
                arm.waitMs = now;
                break;
            }
            if (reached)
            {
                arm.phase = CHECK_AXIS;
                return HAL_OK;
            }
            if (arm.verified >= 10u && arm.corrections < 2u)
            {
                /* 长时间停稳但不在容差内，才按残差修正一次目标。 */
                arm.commandBias += target - measured;
                arm.corrections++;
                arm.phase = COMMAND_AXIS;
                break;
            }
            arm.phase = WAIT_AXIS;
            arm.waitMs = now;
            break;
        }
        case COMMAND_AXIS:
        {
            int32_t pulses;
            float commandTarget = target + arm.commandBias;
            if (!AxisPulses(axis, commandTarget, &pulses))
            {
                if (arm.commandBias == 0.0f || !AxisPulses(axis, target, &pulses))
                    return Fail(reason, "target_out_of_range");
                arm.commandBias = 0.0f;
            }
            status = ZDT_PollAbsolute(axis->address, pulses, axis->rpm,
                                      ARM_AXIS_ACCELERATION);
            if (status == HAL_OK)
            {
                arm.phase = WAIT_AXIS;
                arm.axisCommanded = true;
                arm.verified = 0;
                arm.refRetry = false;
                arm.waitMs = HAL_GetTick();
            }
            break;
        }
        default:
            return Fail(reason, "axis_state");
    }
    if (status == HAL_OK || status == HAL_BUSY) return HAL_BUSY;
    return Fail(reason, status == HAL_TIMEOUT ? "axis_timeout" : "axis_uart");
}

/* 上电先单独把 Z 升到固定 look 高度；此时 X 尚未建立基准，不能走完整 look 动作。 */
HAL_StatusTypeDef Operator_AutoLookZ(bool start, const char **reason)
{
    static float targetMm;
    if (start)
    {
        if (!ArmEncoder_HasReference(ROBOT_Z_ID) || !isfinite(lift.zeroMm) ||
            !ArmEncoder_CoordinateAt(&lift, ARM_LOOK_Z_POS, &targetMm))
            return Fail(reason, "z_uncalibrated");
        arm.phase = CHECK_AXIS;
        arm.active = arm.holding = arm.plane = arm.openOnly = false;
        arm.yawEnabled = arm.targetSent = arm.servoWaiting = false;
        arm.localLook = false;
        arm.localSource = false;
        arm.axisCommanded = false;
        arm.servosStarted = false;
        arm.zPositionValid = false;
        arm.commandBias = 0.0f;
        arm.corrections = 0;
        arm.verified = 0;
        arm.refRetry = false;
        arm.lastPosition = 0;
        arm.step = 0;
        arm.waitMs = HAL_GetTick();
        observation.returning = false;
        return HAL_BUSY;
    }
    if (!isfinite(targetMm)) return Fail(reason, "z_uncalibrated");
    return AxisMove(&lift, targetMm, reason);
}

/* 机械臂在升降和夹持过程中也要刷新已发出的角度，独立于串口轮询。 */
const char *Operator_Service(void)
{
    if (arm.openOnly) return CheckStillOpen(arm.camera);
    if (!arm.active && !arm.holding) return NULL;
    if (!arm.plane && (!isfinite(lift.zeroMm) || !isfinite(reach.zeroMm)))
        return "axis_reference_lost";
    if (arm.plane)
    {
        CameraPose current;
        const char *error = ReadPlanePose(&current);
        if (error) return error;
        if (!NearArmPhase(ROBOT_Z_ID, current.z, arm.camera.z, ARM_POINT_TOL))
            return "z_hold_mismatch";
        if (fabsf(current.yawDeg - arm.planeStartYaw) > PLANE_YAW_SPAN_DEG + PLANE_YAW_TOL_DEG)
            return "plane_yaw_drift";
    }
    if (!ReadArmPosition(ROBOT_X_ID, NULL) || !ReadArmPosition(ROBOT_Z_ID, NULL))
        return "axis_out_of_range";
    DmFeedback dm = DM_Read();
    if (!dm.angleValid || !dm.positionMode || dm.state > 1) return "yaw_feedback";
    if (!arm.yawEnabled) return NULL;
    uint32_t now = HAL_GetTick();
    if (!dm.state)
    {
        if (arm.targetSent || now - arm.enableMs >= 300u) return "yaw_disabled";
        return NULL;
    }
    if (arm.targetSent && now - arm.lastCommandMs >= 10u)
    {
        /* CAN 邮箱瞬时忙时下轮重试；DM 掉线由上方反馈检查发现。 */
        if (DM_Position(arm.yawTarget, YawSpeed()))
            arm.lastCommandMs = now;
    }
    return NULL;
}

static HAL_StatusTypeDef TurnTo(float target, const char **reason)
{
    DmFeedback feedback = DM_Read();
    if (!isfinite(target) || YawForbidden(target * RAD_TO_DEG))
        return Fail(reason, "yaw_forbidden");
    if (feedback.angleValid &&
        YawPathBlocked(feedback.positionRad * RAD_TO_DEG, target * RAD_TO_DEG))
        return Fail(reason, "yaw_forbidden");
    if (!arm.plane && ArmEncoder_HasReference(ROBOT_Z_ID))
    {
        DmFeedback current = DM_Read();
        if (current.angleValid &&
            fabsf(target - current.positionRad) > PLANE_YAW_SPAN_DEG * DEG_TO_RAD &&
            (!arm.zPositionValid || arm.zPosition < ARM_Z_CLEAR_POS - ARM_POINT_TOL))
            return Fail(reason, "z_below_clear");
    }
    if (!arm.yawEnabled)
    {
        if (!DM_Enable()) return Fail(reason, "yaw_enable");
        arm.yawEnabled = true;
        arm.enableMs = HAL_GetTick();
        return HAL_BUSY;
    }
    DmFeedback dm = DM_Read();
    if (dm.state != 1) return HAL_BUSY;
    if (!arm.targetSent || arm.yawTarget != target)
    {
        if (!DM_Position(target, YawSpeed()))
            return Fail(reason, "yaw_send");
        arm.axisCommanded = true;
        arm.targetSent = true;
        arm.yawTarget = target;
        arm.lastCommandMs = HAL_GetTick();
        arm.stableFrames = 0;
        arm.lastSequence = dm.sequence;
    }
    if (dm.sequence == arm.lastSequence) return HAL_BUSY;
    arm.lastSequence = dm.sequence;
    float error = fabsf(dm.positionRad - target) * RAD_TO_DEG /
                  (arm.plane ? 1 : fabsf(ARM_YAW_RATIO));
    float tolerance = arm.plane ? PLANE_YAW_TOL_DEG : ARM_YAW_TOL_DEG;
    arm.stableFrames = error <= tolerance ? arm.stableFrames + 1 : 0;
    return arm.stableFrames >= 3 ? HAL_OK : HAL_BUSY;
}

/* 平面对准只驱动 X。每段发一次相对 FD，丢应答也先核对实际位移。 */
static HAL_StatusTypeDef MovePlaneX(uint16_t target, const char **reason)
{
    const uint8_t id = ROBOT_X_ID;
    HAL_StatusTypeDef status;
    uint8_t flags;
    int32_t targetPosition, position;
    if (!ArmPhasePosition(id, target, &targetPosition) ||
        !ArmPositionAllowed(id, targetPosition, ARM_LIMIT_MARGIN))
        return Fail(reason, "axis_out_of_range");
    switch (arm.phase)
    {
        case CHECK_AXIS:
        case WAIT_AXIS:
            status = ZDT_PollFlags(id, &flags);
            if (status != HAL_OK) break;
            if (flags & ZDT_STATUS_STALL_PROTECTION) return Fail(reason, "axis_stall");
            if (!(flags & ZDT_STATUS_ENABLED)) return Fail(reason, "axis_disabled");
            if (arm.phase == CHECK_AXIS) arm.phase = READ_AXIS;
            else if (flags & ZDT_STATUS_AT_TARGET) arm.phase = VERIFY_AXIS;
            break;
        case READ_AXIS:
        case VERIFY_AXIS:
        {
            status = ArmEncoder_Poll(id);
            if (status != HAL_OK) break;
            if (!ReadArmPosition(id, &position)) return Fail(reason, "axis_out_of_range");
            if (arm.phase == VERIFY_AXIS)
            {
                /* 到位标志配合两次稳定的 31 读数。以实际位置重算下一步，
                 * 不按某一段的预计位移判过冲，也不从未变化的反馈重发 FD。 */
                int32_t travel = position - arm.startPhase;
                if (arm.stepDirection == ZDT_MOTOR_DIR_CCW) travel = -travel;
                int32_t minimum = (int32_t)((uint32_t)arm.pulses * ZDT_POSITION_COUNTS_PER_REV /
                                            (2u * ZDT_PULSES_PER_REVOLUTION));
                if (minimum > ARM_POINT_TOL / 2) minimum = ARM_POINT_TOL / 2;
                if (travel < minimum) arm.verified = 0;
                else if (!arm.verified || abs(position - arm.lastPosition) > ARM_POINT_TOL / 2)
                    arm.verified = 1;
                else ++arm.verified;
                arm.lastPosition = position;
                if (arm.verified < 2)
                {
                    arm.phase = WAIT_AXIS;
                    break;
                }
            }
            int error = targetPosition - position;
            if (abs(error) <= ARM_POINT_TOL)
            {
                arm.phase = CHECK_AXIS;
                if (++arm.settled < 3) return HAL_BUSY;
                arm.settled = 0;
                return HAL_OK;
            }
            arm.settled = 0;
            unsigned n = (unsigned)(abs(error)-24) * ZDT_PULSES_PER_REVOLUTION / ZDT_POSITION_COUNTS_PER_REV;
            arm.pulses = (uint16_t)(n > 32u ? 32u : n);
            arm.startPhase = position;
            arm.verified = 0;
            arm.stepDirection = error > 0 ? ZDT_MOTOR_DIR_CW : ZDT_MOTOR_DIR_CCW;
            arm.phase = COMMAND_AXIS;
            break;
        }
        case COMMAND_AXIS:
            status = ZDT_PollJog(id, arm.stepDirection, arm.pulses);
            if (status == HAL_TIMEOUT) status = HAL_OK;
            if (status == HAL_OK) arm.phase = WAIT_AXIS;
            break;
        default: return Fail(reason, "axis_state");
    }
    if (status == HAL_OK || status == HAL_BUSY) return HAL_BUSY;
    return Fail(reason, status == HAL_TIMEOUT ? "axis_timeout" : "axis_uart");
}

static HAL_StatusTypeDef MoveTool(const char **reason)
{
    HAL_StatusTypeDef status;
    if (observation.returning && arm.localLook)
    {
        switch (arm.step)
        {
            case 0: status = AxisMove(&lift, arm.dest.heightMm, reason); break;
            case 1: status = AxisMove(&reach, arm.dest.radiusMm, reason); break;
            case 2: status = TurnTo(arm.dest.motorRad, reason); break;
            default: return Fail(reason, "tool_state");
        }
        if (status != HAL_OK) return status;
        if (++arm.step < 3u) return HAL_BUSY;
        arm.active = false;
        arm.holding = true;
        return HAL_OK;
    }
    switch (arm.step)
    {
        case 0: status = AxisMove(&lift, fmaxf(ARM_CLEAR_Z_MM,arm.dest.heightMm), reason); break;
        case 1: status = AxisMove(&reach, ARM_PARK_RADIUS_MM, reason); break;
        case 2: status = TurnTo(arm.dest.motorRad, reason); break;
        case 3: status = AxisMove(&reach, arm.dest.radiusMm, reason); break;
        case 4: status = AxisMove(&lift, arm.dest.heightMm, reason); break;
        case 5: status = TurnTo(arm.dest.motorRad, reason); break;
        default: return Fail(reason, "tool_state");
    }
    if (status != HAL_OK) return status;
    if (++arm.step < 6u) return HAL_BUSY;
    arm.active = false;
    arm.holding = true;
    return HAL_OK;
}

static HAL_StatusTypeDef PrepareObservation(const char **reason)
{
    CameraPose current;
    const char *error = ReadObservation(&current);
    if (observation.enabling)
    {
        HAL_StatusTypeDef status = ZDT_PollEnable(observation.enabling);
        if (status == HAL_BUSY) return HAL_BUSY;
        observation.enabling = 0;
        if (status != HAL_OK) return Fail(reason, "axis_enable");
        return HAL_BUSY;
    }
    if (error)
    {
        if (!strcmp(error, "axis_stall") || !strcmp(error, "axis_out_of_range") ||
            !strcmp(error, "look_out_of_range") ||
            HAL_GetTick() - observation.startedMs >= ARM_LOOK_READY_MS)
            return Fail(reason, error);
        uint8_t id = 0;
        if (!strcmp(error, "x_disabled")) id = ROBOT_X_ID;
        if (!strcmp(error, "z_disabled")) id = ROBOT_Z_ID;
        if (id && !(observation.attempted & (1u << id)) &&
            ReadArmPosition(ROBOT_X_ID, NULL) && ReadArmPosition(ROBOT_Z_ID, NULL))
        {
            observation.enabling = id;
            observation.attempted |= 1u << id;
        }
        return HAL_BUSY;
    }

    if (!observation.valid)
    {
        /* 始终使用实测固定的拍照位（X 逻辑相位 44626、Z=33899、达妙=+90°）；
         * X 的 0x31 原始相位按齿轮安装相位偏移换算回逻辑相位。 */
        observation.pose = (CameraPose){
            .x = ArmXRawPhase(ARM_LOOK_X_PHASE),
            .z = ARM_LOOK_Z_PHASE,
            .yawDeg = ARM_LOOK_YAW_DEG
        };
        observation.valid = true;
    }
    DmFeedback dm = DM_Read();
    float limit = dm.maxRad * RAD_TO_DEG;
    float target;
    if (AtObservation(current))
    {
        /* 已在拍照位：达妙仍在保持时直接通过；若 stop 后已松轴，重新使能并按拍照角锁住，
         * 避免底盘移动或拍照期间机械臂漂移。 */
        if (!dm.angleValid || !dm.positionMode || !(dm.maxRad > 0))
            return Fail(reason, "yaw_feedback");
        if (!ChooseYawBranch(observation.pose.yawDeg, current.yawDeg, -limit, limit, &target))
            return Fail(reason, "look_out_of_range");
        if (arm.holding && arm.yawEnabled && dm.state == 1 &&
            fabsf(dm.positionRad - target * DEG_TO_RAD) <= ARM_YAW_TOL_DEG * DEG_TO_RAD)
        {
            observation.waiting = false;
            return HAL_OK;
        }
        HAL_StatusTypeDef status = TurnTo(target * DEG_TO_RAD, reason);
        if (status != HAL_OK) return status;
        arm.dest.motorRad = target * DEG_TO_RAD;
        arm.active = false;
        arm.holding = true;
        observation.waiting = false;
        return HAL_OK;
    }
    observation.waiting = false;

    /* 直接按展开绝对坐标换算拍照位目标，避免超过一圈后单圈值混叠。 */
    if (!ArmEncoder_CoordinateAt(&reach, ARM_LOOK_X_POS, &arm.dest.radiusMm) ||
        !ArmEncoder_CoordinateAt(&lift, ARM_LOOK_Z_POS, &arm.dest.heightMm) ||
        !AxisPulses(&lift, ARM_CLEAR_Z_MM, NULL) ||
        !AxisPulses(&reach, ARM_PARK_RADIUS_MM, NULL) ||
        !AxisPulses(&reach, arm.dest.radiusMm, NULL) ||
        !AxisPulses(&lift, arm.dest.heightMm, NULL) ||
        !ChooseYawBranch(observation.pose.yawDeg, current.yawDeg, -limit, limit, &target))
        return Fail(reason, "look_out_of_range");
    arm.dest.motorRad = target * DEG_TO_RAD;
    observation.returning = true;
    /* X 已在拍照位附近且回转变化不超过避障联锁允许的小角度时，无需抬到
     * 避障高度再收臂回转：直接按 Z→X→回转顺序走到拍照位，既安全也更快。 */
    float currentRadius;
    bool localLook =
        fabsf(remainderf(current.yawDeg - observation.pose.yawDeg, 360.0f)) <= PLANE_YAW_SPAN_DEG &&
        ArmEncoder_Coordinate(&reach, current.x, &currentRadius) &&
        fabsf(currentRadius - arm.dest.radiusMm) <= 5.0f;
    StartMotion();
    arm.localLook = localLook;
    return HAL_BUSY;
}

static HAL_StatusTypeDef Look(const char **reason)
{
    if (observation.waiting) return PrepareObservation(reason);
    HAL_StatusTypeDef status = MoveTool(reason);
    if (status != HAL_OK) return status;
    CameraPose current;
    const char *error = ReadObservation(&current);
    if (error) return Fail(reason, error);
    if (!AtObservation(current)) return Fail(reason, "look_not_reached");
    observation.returning = false;
    return HAL_OK;
}

static HAL_StatusTypeDef MoveServo(ServoPoint point, const char **reason)
{
    ServoId id = Servo_ForPoint(point);
    if (!arm.servoWaiting)
    {
        if (Servo_Move(id, CalibrationStore_GetAngle(point)) != HAL_OK)
            return Fail(reason, id == SERVO_TRAY ? "tray_pwm" : "gripper_pwm");
        arm.servoWaiting = true;
    }
    if (Servo_Busy(id)) return HAL_BUSY;
    arm.servoWaiting = false;
    return HAL_OK;
}

static HAL_StatusTypeDef MovePlane(OperatorCode code, const char **reason)
{
    HAL_StatusTypeDef status;
    if (arm.openOnly)
    {
        const char *error = CheckStillOpen(arm.camera);
        if (error) return Fail(reason, error);
        status = MoveServo(code == OP_PLANE_CLOSE ? GRIP_CLOSE : GRIP_OPEN, reason);
        if (status == HAL_OK) arm.openOnly = arm.active = false;
        return status;
    }
    if (code == OP_PLANE_OPEN)
    {
        CameraPose current;
        const char *error = ReadPlanePose(&current);
        if (error) return Fail(reason, error);
        if (!PlaneAligned(current, arm.camera)) return Fail(reason, "plane_not_aligned");
        status = MoveServo(GRIP_OPEN, reason);
    }
    else if (arm.step == 0)
    {
        status = TurnTo(arm.camera.yawDeg * DEG_TO_RAD, reason);
        if (status == HAL_OK)
        {
            arm.step = 1;
            return HAL_BUSY;
        }
    }
    else status = MovePlaneX(arm.camera.x, reason);

    if (status != HAL_OK) return status;
    arm.active = false;
    arm.holding = true;
    return HAL_OK;
}

/* 舵机与机械臂动作并行：取放开始时先把料盘转到目标槽、夹爪张开/半开，
 * 不在这里等待到位；机械臂同时抬升、收臂、回转。夹爪在伸向取料点前、
 * 料盘在伸向放料槽前再确认到位，避免边转料盘边把机械臂伸进去。
 * 调用时机由 StartServosAfterArm 控制：先让机械臂发出动作命令，
 * 再启动料盘/夹爪，避免舵机抢在机械臂前面先动。 */
static HAL_StatusTypeDef StartServos(const Transfer *job, const char **reason)
{
    ServoPoint tray = (ServoPoint)(TRAY_FIRST + job->slot);
    ServoPoint grip = job->loading ? GRIP_OPEN : GRIP_PARTIAL;
    if (Servo_Move(SERVO_TRAY, CalibrationStore_GetAngle(tray)) != HAL_OK)
        return Fail(reason, "tray_pwm");
    if (Servo_Move(SERVO_GRIP, CalibrationStore_GetAngle(grip)) != HAL_OK)
        return Fail(reason, "gripper_pwm");
    return HAL_OK;
}

/* 机械臂轴命令已发出后再启动舵机，让机械臂先动、料盘随后同步转动。 */
static HAL_StatusTypeDef StartServosAfterArm(const Transfer *job, bool source,
                                             const char **reason)
{
    if (!source || arm.servosStarted || !arm.axisCommanded) return HAL_OK;
    HAL_StatusTypeDef status = StartServos(job, reason);
    if (status != HAL_OK) return status;
    arm.servosStarted = true;
    return HAL_OK;
}

static bool CanLocalSource(const ArmPose *pose)
{
    CameraPose current;
    if (ReadPlanePose(&current) != NULL) return false;
    float radius, height;
    if (!ArmEncoder_Coordinate(&reach, current.x, &radius) ||
        !ArmEncoder_Coordinate(&lift, current.z, &height)) return false;
    float yawDeg = (current.yawDeg - ARM_YAW_ZERO_DEG) / ARM_YAW_RATIO;
    float dyaw = fabsf(remainderf(yawDeg - pose->yawDeg, 360.0f));
    return fabsf(radius - pose->radiusMm) <= LOCAL_SOURCE_RADIUS_MM &&
           fabsf(height - pose->heightMm) <= LOCAL_SOURCE_HEIGHT_MM &&
           dyaw <= LOCAL_SOURCE_YAW_DEG;
}

/* 旧 look 位到转盘近侧目标只差几毫米/几度：直接到抓取高度、转到目标角、伸到目标半径，
 * 不再先抬到避障高度再收臂到停车半径。仅用于装车取料且偏差在安全范围内。 */
static HAL_StatusTypeDef AlignSourceLocal(const Transfer *job, const ArmPose *pose,
                                          const char **reason)
{
    HAL_StatusTypeDef status;
    switch (arm.step)
    {
        case 0:
            /* 先启动机械臂；轴命令发出后由下方统一启动舵机。 */
            status = AxisMove(&lift, pose->heightMm, reason);
            break;
        case 1:
            status = TurnTo(pose->motorRad, reason);
            break;
        case 2:
            status = StartServosAfterArm(job, true, reason);
            if (status != HAL_OK) return status;
            if (!arm.servosStarted)
            {
                /* 前序轴都已在目标位、没有发出新的轴命令：直接启动舵机。 */
                status = StartServos(job, reason);
                if (status != HAL_OK) return status;
                arm.servosStarted = true;
            }
            if (Servo_Busy(SERVO_GRIP)) return HAL_BUSY;
            status = AxisMove(&reach, pose->radiusMm, reason);
            break;
        default: return Fail(reason, "align_state");
    }
    HAL_StatusTypeDef servo = StartServosAfterArm(job, true, reason);
    if (servo != HAL_OK) return servo;
    if (status != HAL_OK) return status;
    if (++arm.step < 3u) return HAL_BUSY;
    arm.step = 0;
    return HAL_OK;
}

static HAL_StatusTypeDef Align(const Transfer *job, bool source, const char **reason)
{
    const ArmPose *pose = source ? &arm.source : &arm.dest;
    HAL_StatusTypeDef status;
    if (source && job->loading)
    {
        if (arm.step == 0 && !arm.localSource && CanLocalSource(pose))
            arm.localSource = true;
        if (arm.localSource) return AlignSourceLocal(job, pose, reason);
    }
    switch (arm.step)
    {
        case 0:
            /* 装车先选空槽，卸车先选队头；先让机械臂抬起，轴命令发出后
             * 再同步启动料盘和夹爪舵机。 */
            status = AxisMove(&lift, ARM_CLEAR_Z_MM, reason);
            break;
        case 1: status = AxisMove(&reach, ARM_PARK_RADIUS_MM, reason); break;
        case 2: status = HAL_OK; break;  /* 舵机已启动，不阻塞机械臂 */
        case 3: status = TurnTo(pose->motorRad, reason); break;
        case 4:
            status = StartServosAfterArm(job, source, reason);
            if (status != HAL_OK) return status;
            if (source && !arm.servosStarted)
            {
                /* 前序轴都已在目标位、没有发出新的轴命令：直接启动舵机。 */
                status = StartServos(job, reason);
                if (status != HAL_OK) return status;
                arm.servosStarted = true;
            }
            /* 抓取前确认夹爪已张开/半开到位。 */
            if (source && Servo_Busy(SERVO_GRIP)) return HAL_BUSY;
            /* 装车时目标在料盘，卸车时源在料盘：伸入料盘前等料盘转到位。 */
            if ((source != job->loading) && Servo_Busy(SERVO_TRAY)) return HAL_BUSY;
            status = AxisMove(&reach, pose->radiusMm, reason);
            break;
        default: return Fail(reason, "align_state");
    }
    HAL_StatusTypeDef servo = StartServosAfterArm(job, source, reason);
    if (servo != HAL_OK) return servo;
    if (status != HAL_OK) return status;
    if (++arm.step < 5u) return HAL_BUSY;
    arm.step = 0;
    return HAL_OK;
}

HAL_StatusTypeDef Operator_Step(const Transfer *job, OperatorStage stage, const char **reason)
{
    if (job->look) return Look(reason);
    if (!arm.active) return Fail(reason, "arm_not_ready");
    if (job->code >= OP_PLANE_ALIGN)
        return stage == MOVE_TOOL ? MovePlane(job->code, reason) : Fail(reason, "tool_stage");
    if (job->code == OP_MOVE) return stage == MOVE_TOOL ? MoveTool(reason) : Fail(reason, "tool_stage");
    switch (stage)
    {
        case ALIGN_SOURCE: return Align(job, true, reason);
        case LOWER_SOURCE:
            /* 快速路径已在 AlignSourceLocal 里直接到抓取高度，无需再抬/降一次。 */
            if (arm.localSource)
            {
                arm.localSource = false;
                return HAL_OK;
            }
            return AxisMove(&lift, arm.source.heightMm, reason);
        case GRIP: return MoveServo(GRIP_CLOSE, reason);
        case LIFT_SOURCE: return AxisMove(&lift, ARM_CLEAR_Z_MM, reason);
        case ALIGN_DEST: return Align(job, false, reason);
        case LOWER_DEST: return AxisMove(&lift, arm.dest.heightMm, reason);
        case RELEASE: return MoveServo(job->loading ? GRIP_PARTIAL : GRIP_OPEN, reason);
        case RETRACT:
        {
            HAL_StatusTypeDef status;
            if (arm.step == 0) status = AxisMove(&lift, ARM_CLEAR_Z_MM, reason);
            else if (arm.step == 1) status = AxisMove(&reach, ARM_PARK_RADIUS_MM, reason);
            else status = MoveServo(GRIP_OPEN, reason);
            if (status != HAL_OK) return status;
            if (++arm.step < (job->loading ? 3u : 2u)) return HAL_BUSY;
            if (!DM_Stop()) return Fail(reason, "yaw_stop");
            arm.active = false;
            arm.yawEnabled = false;
            arm.targetSent = false;
            return HAL_OK;
        }
        default: return Fail(reason, "operator_stage");
    }
}

HAL_StatusTypeDef Operator_Stop(void)
{
    if (observation.enabling) ZDT_CancelRequest();
    observation.enabling = 0;
    observation.returning = observation.waiting = false;
    Servo_Hold();
    if (arm.openOnly)
    {
        arm.openOnly = arm.active = arm.servoWaiting = false;
        return HAL_OK;
    }
    bool ok = DM_Stop();
    if (arm.active || arm.holding)
    {
        if (!arm.plane && ZDT_Stepper_Stop(lift.address) != HAL_OK) ok = false;
        if (ZDT_Stepper_Stop(reach.address) != HAL_OK) ok = false;
    }
    /* 停止后保持夹爪当前 PWM 和升降电机的保持力。 */
    arm.active = false;
    arm.holding = false;
    arm.plane = false;
    arm.localLook = false;
    arm.localSource = false;
    arm.axisCommanded = false;
    arm.servosStarted = false;
    arm.yawEnabled = false;
    arm.targetSent = false;
    arm.servoWaiting = false;
    arm.zPositionValid = false;
    arm.phase = CHECK_AXIS;
    arm.step = 0;
    return ok ? HAL_OK : HAL_ERROR;
}

