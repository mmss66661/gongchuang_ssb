#include "robot_devices.h"
#include "arm_config.h"
#include "arm_calibration.h"
#include <stdlib.h>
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

static float YawSpeed(bool look, bool plane)
{
    if (plane) return PLANE_YAW_SPEED_DPS * DEG_TO_RAD;
    return ARM_YAW_SPEED_DPS * DEG_TO_RAD * (look ? 1.0f : fabsf(ARM_YAW_RATIO));
}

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
    bool look, plane, openOnly, holding, initialMatch;
    int32_t startPhase, lastPosition;
    uint8_t stepDirection;
    int64_t axisCounts;
    uint16_t pulses;
    unsigned settled, verified;
    bool active, yawEnabled, targetSent, servoWaiting;
    float yawTarget, planeStartYaw;
    uint32_t lastCommandMs, enableMs, lastSequence;
    unsigned stableFrames, step;
    AxisPhase phase;
} arm;

static bool InRange(float value, float min, float max)
{
    return isfinite(value) && value >= min && value <= max;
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

static bool InCameraReturnArc(float yaw)
{
    return InRange(yaw, ARM_CAMERA_YAW_MIN, ARM_CAMERA_YAW_MAX);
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

static bool RawPhaseNear(uint16_t a, uint16_t b)
{
    uint16_t difference = a - b;
    return difference <= ARM_POINT_TOL ||
           difference >= ZDT_POSITION_COUNTS_PER_REV - ARM_POINT_TOL;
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

static bool PlaneAligned(CameraPose current, CameraPose target)
{
    return NearArmPhase(ROBOT_X_ID, current.x, target.x, ARM_POINT_TOL) &&
           NearArmPhase(ROBOT_Z_ID, current.z, target.z, ARM_POINT_TOL) &&
           fabsf(current.yawDeg - target.yawDeg) <= PLANE_YAW_TOL_DEG;
}

static const char *PreparePlane(const Transfer *job)
{
    CameraPose target = {.x=(uint16_t)job->x, .z=(uint16_t)job->baseZ, .yawDeg=job->y};
    if (job->code == OP_PLANE_OPEN && !arm.holding)
    {
        const char *error = CheckStillOpen(target);
        if (error) return error;
        if (!Servo_InRange(SERVO_GRIP, CalibrationStore_GetAngle(GRIP_OPEN)))
            return "gripper_uncalibrated";
        arm.camera = target;
        arm.openOnly = true;
        arm.active = true;
        arm.servoWaiting = false;
        return NULL;
    }
    CameraPose current;
    const char *error = ReadPlanePose(&current);
    if (error) return error;
    float startYaw = arm.plane && arm.holding ? arm.planeStartYaw : current.yawDeg;
    if (!NearArmPhase(ROBOT_Z_ID, current.z, target.z, ARM_POINT_TOL))
        return "z_hold_mismatch";
    if (!ArmPhaseTargetAllowed(ROBOT_X_ID, target.x) ||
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
    arm.look = false;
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
    /* 同时约束机械回转范围和驱动器 PMAX，目标角允许跨 atan2 的正负 180 度。 */
    float a = (-maxRad * RAD_TO_DEG - ARM_YAW_ZERO_DEG) / ARM_YAW_RATIO;
    float b = ( maxRad * RAD_TO_DEG - ARM_YAW_ZERO_DEG) / ARM_YAW_RATIO;
    float lo = fmaxf(ARM_YAW_MIN_DEG, fminf(a,b));
    float hi = fminf(ARM_YAW_MAX_DEG, fmaxf(a,b));
    if (!Kin_AngleBranch(q.yawDeg, previousDeg, lo, hi, &pose->yawDeg)) return false;
    pose->radiusMm = hypotf(point.xMm, point.yMm);
    pose->heightMm = q.heightMm;
    pose->motorRad = (ARM_YAW_ZERO_DEG + pose->yawDeg * ARM_YAW_RATIO) * DEG_TO_RAD;
    return pose->radiusMm > 0 &&
           InRange(pose->radiusMm, reach.minMm, reach.maxMm) &&
           InRange(pose->heightMm, lift.minMm, tool ? lift.maxMm : ARM_CLEAR_Z_MM) &&
           AxisPulses(&reach, pose->radiusMm, NULL) &&
           AxisPulses(&lift, pose->heightMm, NULL) &&
           InRange(pose->yawDeg, ARM_YAW_MIN_DEG, ARM_YAW_MAX_DEG) &&
           InRange(pose->motorRad, -maxRad, maxRad);
}

static bool GeometryReady(void)
{
    if (!AxisCalibrated(&lift) || !AxisCalibrated(&reach) ||
        !isfinite(ARM_YAW_MIN_DEG) || !isfinite(ARM_YAW_MAX_DEG) ||
        !(ARM_YAW_MIN_DEG < ARM_YAW_MAX_DEG) || !isfinite(ARM_YAW_ZERO_DEG) ||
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

bool Operator_IsLook(const Transfer *job)
{
    /* 上位机固定的 LOOK_POSE 位于机械盲区，专用作示教位别名。 */
    return job->code == OP_MOVE && job->x == 0 && job->y == 0 && job->baseZ == 0.25f;
}

bool Operator_Holding(void) { return arm.holding; }

const char *Operator_Prepare(const Transfer *job)
{
    if (job->code >= OP_PLANE_ALIGN) return PreparePlane(job);
    bool tool = job->code == OP_MOVE, look = Operator_IsLook(job);
    bool atSavedPose = false;
    CameraPose saved = {0};
    if (look)
    {
        if (!CalibrationStore_ReadCamera(&saved)) return "look_unset";
        if (!Calibration_CameraReady()) return "look_turn_unconfirmed";
        if (!CameraPoseAllowed(saved)) return "look_out_of_range";
    }
    else if (!(tool ? GeometryReady() : Operator_Calibrated())) return "arm_uncalibrated";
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
    if (look)
    {
        CameraPose current = {.yawDeg = dm.positionRad * RAD_TO_DEG};
        if (!ArmEncoder_Get(ROBOT_X_ID, &current.x) || !ArmEncoder_Get(ROBOT_Z_ID, &current.z))
            return "look_no_feedback";
        if (!CameraPoseAllowed(current) || fabsf(saved.yawDeg * DEG_TO_RAD) > dm.maxRad)
            return "look_out_of_range";
        ZDT_Feedback xf = ZDT_GetFeedback(ROBOT_X_ID), zf = ZDT_GetFeedback(ROBOT_Z_ID);
        if (!xf.online || !zf.online) return "look_no_feedback";
        if ((xf.flags | zf.flags) & ZDT_STATUS_STALL_PROTECTION) return "axis_stall";
        if (!(xf.flags & zf.flags & ZDT_STATUS_ENABLED)) return "axis_disabled";
        atSavedPose = NearArmPhase(ROBOT_X_ID, current.x, saved.x, ARM_POINT_TOL) &&
                      NearArmPhase(ROBOT_Z_ID, current.z, saved.z, ARM_POINT_TOL) &&
                      fabsf(current.yawDeg - saved.yawDeg) <= ARM_YAW_TOL_DEG;
        /* 已在拍照位时只复核当前位置。异位自动回位沿用已验证的旧路径。 */
        if (!atSavedPose &&
            (!InCameraReturnArc(current.yawDeg) || !InCameraReturnArc(saved.yawDeg)))
            return "look_pose_required";
        arm.camera = saved;
    }
    else
    {
        if (!ReadArmPosition(ROBOT_X_ID, NULL) || !ReadArmPosition(ROBOT_Z_ID, NULL))
            return "axis_out_of_range";
        float current = (dm.positionRad * RAD_TO_DEG - ARM_YAW_ZERO_DEG) / ARM_YAW_RATIO;
        if (!InRange(current, ARM_YAW_MIN_DEG, ARM_YAW_MAX_DEG)) return "yaw_out_of_range";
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
    }
    arm.look = look;
    arm.initialMatch = atSavedPose;
    arm.plane = false;
    arm.holding = false;
    arm.verified = arm.settled = arm.stableFrames = 0;
    arm.active = true;
    arm.servoWaiting = false;
    arm.phase = CHECK_AXIS;
    arm.step = 0;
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
                if (!(flags & ZDT_STATUS_ENABLED)) arm.phase = ENABLE_AXIS;
                else arm.phase = READ_AXIS;
            }
            else if (!(flags & ZDT_STATUS_ENABLED)) return Fail(reason, "axis_disabled");
            else if (flags & ZDT_STATUS_AT_TARGET) arm.phase = VERIFY_AXIS;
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
            int32_t position;
            if (!ReadArmPosition(axis->address, &position))
                return Fail(reason, "axis_out_of_range");
            if (!ArmEncoder_ReferenceMatches(axis->address, arm.axisCounts, position))
            {
                ArmEncoder_ClearReference(axis->address);
                return Fail(reason, "axis_reference_lost");
            }
            KinScale scale = {axis->mmPerRev, axis->zeroMm};
            float motorMm = Kin_AxisMm(scale, arm.axisCounts, ZDT_POSITION_COUNTS_PER_REV);
            float measured = ArmMeasuredCoordinate(axis->address, motorMm);
            if (!InRange(measured, axis->minMm - ARM_AXIS_TOL_MM, axis->maxMm + ARM_AXIS_TOL_MM))
                return Fail(reason, "axis_out_of_range");
            if (fabsf(measured - target) <= ARM_AXIS_TOL_MM)
            {
                arm.phase = CHECK_AXIS;
                return HAL_OK;
            }
            arm.phase = arm.phase == READ_AXIS_ENCODER ? COMMAND_AXIS : WAIT_AXIS;
            break;
        }
        case COMMAND_AXIS:
        {
            int32_t pulses;
            if (!AxisPulses(axis, target, &pulses)) return Fail(reason, "target_out_of_range");
            status = ZDT_PollAbsolute(axis->address, pulses, axis->rpm,
                                      ARM_AXIS_ACCELERATION);
            if (status == HAL_OK) arm.phase = WAIT_AXIS;
            break;
        }
        default:
            return Fail(reason, "axis_state");
    }
    if (status == HAL_OK || status == HAL_BUSY) return HAL_BUSY;
    return Fail(reason, status == HAL_TIMEOUT ? "axis_timeout" : "axis_uart");
}

/* 机械臂在升降和夹持过程中也要刷新已发出的角度，独立于串口轮询。 */
const char *Operator_Service(void)
{
    if (arm.openOnly) return CheckStillOpen(arm.camera);
    if (!arm.active && !arm.holding) return NULL;
    if (!arm.look && !arm.plane && (!isfinite(lift.zeroMm) || !isfinite(reach.zeroMm)))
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
    if (arm.look && !arm.initialMatch &&
        !InRange(dm.positionRad * RAD_TO_DEG, ARM_CAMERA_YAW_MIN - ARM_YAW_TOL_DEG,
                 ARM_CAMERA_YAW_MAX + ARM_YAW_TOL_DEG)) return "yaw_out_of_range";
    if (arm.look)
    {
        ZDT_Feedback xf = ZDT_GetFeedback(ROBOT_X_ID), zf = ZDT_GetFeedback(ROBOT_Z_ID);
        if (!xf.online || !zf.online) return "look_no_feedback";
        if ((xf.flags | zf.flags) & ZDT_STATUS_STALL_PROTECTION) return "axis_stall";
        if (!(xf.flags & zf.flags & ZDT_STATUS_ENABLED)) return "axis_disabled";
    }
    if (arm.look && arm.step >= 1)
    {
        uint16_t x,z;
        uint16_t targetZ = arm.holding || arm.step >= 5 ? arm.camera.z : ARM_CARRY_Z;
        if (!ArmEncoder_Get(ROBOT_X_ID, &x) || !ArmEncoder_Get(ROBOT_Z_ID, &z) ||
            (arm.step == 2 && !NearArmPhase(ROBOT_X_ID, x, ARM_HOME_X, 2 * ARM_POINT_TOL)) ||
            (arm.step >= 4 && !NearArmPhase(ROBOT_X_ID, x, arm.camera.x, 2 * ARM_POINT_TOL)) ||
            (arm.step != 4 && !NearArmPhase(ROBOT_Z_ID, z, targetZ, 2 * ARM_POINT_TOL)) ||
            (arm.step >= 3 && fabsf(dm.positionRad - arm.camera.yawDeg * DEG_TO_RAD) >
                              2 * ARM_YAW_TOL_DEG * DEG_TO_RAD))
            return "look_drift";
    }
    if (!arm.yawEnabled) return NULL;
    uint32_t now = HAL_GetTick();
    if (!dm.state)
    {
        if (arm.targetSent || now - arm.enableMs >= 300u) return "yaw_disabled";
        return NULL;
    }
    if (arm.targetSent && now - arm.lastCommandMs >= 10u)
    {
        if (!DM_Position(arm.yawTarget, YawSpeed(arm.look, arm.plane)))
            return "yaw_send";
        arm.lastCommandMs = now;
    }
    return NULL;
}

static HAL_StatusTypeDef TurnTo(float target, const char **reason)
{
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
        if (!DM_Position(target, YawSpeed(arm.look, arm.plane)))
            return Fail(reason, "yaw_send");
        arm.targetSent = true;
        arm.yawTarget = target;
        arm.lastCommandMs = HAL_GetTick();
        arm.stableFrames = 0;
        arm.lastSequence = dm.sequence;
    }
    if (dm.sequence == arm.lastSequence) return HAL_BUSY;
    arm.lastSequence = dm.sequence;
    float error = fabsf(dm.positionRad - target) * RAD_TO_DEG /
                  ((arm.look || arm.plane) ? 1 : fabsf(ARM_YAW_RATIO));
    float tolerance = arm.plane ? PLANE_YAW_TOL_DEG : ARM_YAW_TOL_DEG;
    arm.stableFrames = error <= tolerance ? arm.stableFrames + 1 : 0;
    return arm.stableFrames >= 3 ? HAL_OK : HAL_BUSY;
}

/* 在实测行程内展开 31 读数。每段发一次相对 FD，丢应答也先核对实际位移。
 * verifyOnly 用在重复拍照和最终复核，禁止从低位偷偷补水平位移。 */
static HAL_StatusTypeDef CameraAxis(uint8_t id, uint16_t target, bool verifyOnly, const char **reason)
{
    HAL_StatusTypeDef status;
    uint8_t flags;
    int32_t targetPosition, position;
    if (!ArmPhasePosition(id, target, &targetPosition) ||
        !ArmPositionAllowed(id, targetPosition, ARM_LIMIT_MARGIN) ||
        (id == ROBOT_Z_ID && targetPosition < ARM_CAMERA_MIN_Z))
        return Fail(reason, "look_out_of_range");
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
            if (!ReadArmPosition(id, &position) ||
                (id == ROBOT_Z_ID && position < ARM_CAMERA_MIN_Z)) return Fail(reason, "look_out_of_range");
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
            if (verifyOnly) return Fail(reason, "look_drift");
            arm.settled = 0;
            unsigned n = (unsigned)(abs(error)-24) * ZDT_PULSES_PER_REVOLUTION / ZDT_POSITION_COUNTS_PER_REV;
            unsigned limit = arm.plane ? 32u : ARM_JOG_FAST_PULSES;
            arm.pulses = (uint16_t)(n > limit ? limit : n);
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
    if (arm.look)
    {
        /* 已在拍照位时只复核三轴，不反复升降。尚未使能的步进轴须先由操作者确认。 */
        if (arm.initialMatch && arm.step == 0) arm.step = 5;
        switch (arm.step)
        {
            case 0: status = CameraAxis(ROBOT_Z_ID, ARM_CARRY_Z, false, reason); break;
            case 1: status = CameraAxis(ROBOT_X_ID, ARM_HOME_X, false, reason); break;
            case 2: status = TurnTo(arm.camera.yawDeg * DEG_TO_RAD, reason); break;
            case 3: status = CameraAxis(ROBOT_X_ID, arm.camera.x, false, reason); break;
            case 4: status = CameraAxis(ROBOT_Z_ID, arm.camera.z, false, reason); break;
            case 5: status = CameraAxis(ROBOT_X_ID, arm.camera.x, true, reason); break;
            case 6: status = CameraAxis(ROBOT_Z_ID, arm.camera.z, true, reason); break;
            case 7:
            {
                if (!arm.initialMatch)
                    status = TurnTo(arm.camera.yawDeg * DEG_TO_RAD, reason);
                else
                {
                    DmFeedback dm = DM_Read();
                    status = fabsf(dm.positionRad * RAD_TO_DEG - arm.camera.yawDeg) <= ARM_YAW_TOL_DEG
                             ? HAL_OK : Fail(reason, "look_drift");
                }
                break;
            }
            default: return Fail(reason, "look_state");
        }
    }
    else
    {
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
    }
    if (status != HAL_OK) return status;
    if (++arm.step < (arm.look ? 8u : 6u)) return HAL_BUSY;
    arm.active = false;
    arm.holding = true;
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
        status = MoveServo(GRIP_OPEN, reason);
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
    else status = CameraAxis(ROBOT_X_ID, arm.camera.x, false, reason);

    if (status != HAL_OK) return status;
    arm.active = false;
    arm.holding = true;
    return HAL_OK;
}

static HAL_StatusTypeDef Align(const Transfer *job, bool source, const char **reason)
{
    const ArmPose *pose = source ? &arm.source : &arm.dest;
    HAL_StatusTypeDef status;
    switch (arm.step)
    {
        case 0: status = AxisMove(&lift, ARM_CLEAR_Z_MM, reason); break;
        case 1: status = AxisMove(&reach, ARM_PARK_RADIUS_MM, reason); break;
        /* 装车先选空槽，卸车先选队头。仅在抬升并收臂后转一次，不带料换槽。 */
        case 2: status = source ? MoveServo((ServoPoint)(TRAY_FIRST + job->slot), reason)
                                : HAL_OK; break;
        case 3: status = TurnTo(pose->motorRad, reason); break;
        case 4: status = AxisMove(&reach, pose->radiusMm, reason); break;
        case 5: status = MoveServo(job->loading ? GRIP_OPEN : GRIP_PARTIAL, reason); break;
        default: return Fail(reason, "align_state");
    }
    if (status != HAL_OK) return status;
    if (++arm.step < (source ? 6u : 5u)) return HAL_BUSY;
    arm.step = 0;
    return HAL_OK;
}

HAL_StatusTypeDef Operator_Step(const Transfer *job, OperatorStage stage, const char **reason)
{
    if (!arm.active) return Fail(reason, "arm_not_ready");
    if (job->code >= OP_PLANE_ALIGN)
        return stage == MOVE_TOOL ? MovePlane(job->code, reason) : Fail(reason, "tool_stage");
    if (job->code == OP_MOVE) return stage == MOVE_TOOL ? MoveTool(reason) : Fail(reason, "tool_stage");
    switch (stage)
    {
        case ALIGN_SOURCE: return Align(job, true, reason);
        case LOWER_SOURCE: return AxisMove(&lift, arm.source.heightMm, reason);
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
    arm.look = false;
    arm.plane = false;
    arm.yawEnabled = false;
    arm.targetSent = false;
    arm.servoWaiting = false;
    arm.phase = CHECK_AXIS;
    arm.step = 0;
    return ok ? HAL_OK : HAL_ERROR;
}

