#include "arm_demo.h"
#include "arm_config.h"
#include "arm_encoder.h"
#include "arm_travel.h"
#include "damiao.h"
#include "gpio.h"
#include "servo.h"
#include "zdt_stepper.h"
#include <stdlib.h>

#define DEG_TO_RAD 0.017453292519943295f
#define KEY_RUN    (1u << 6)
#define KEY_STOP   (1u << 7)
#define STABLE_READS 3u
#define GUARD_COUNTS (ARM_POINT_TOL * 2)

_Static_assert(ARM_PICK_Z >= 0 && ARM_PICK_Z < ARM_HOME_Z && ARM_HOME_Z < ARM_CARRY_Z && ARM_CARRY_Z < 65536,
               "Teach points must be within one encoder turn");
_Static_assert(ARM_PICK_X >= 0 && ARM_PICK_X < ARM_HOME_X && ARM_HOME_X < 65536, "X direction");
_Static_assert(ARM_POINT_TOL >= 45, "Need space for 24-count guard and one pulse");

typedef enum { FLAGS_Z, PHASE_Z, FLAGS_X, PHASE_X, ENABLE_AXIS, STEP_AXIS } RequestPhase;
typedef struct
{
    uint8_t id, flags;
    int32_t value, hold;
    bool locked;
} Axis;

static DemoView view;
static Axis z, x;
static struct
{
    RequestPhase request;
    Axis *axis;
    int32_t start, expected;
    uint16_t pulses;
    bool enabling, pending, first;
    unsigned stable, arrived;
    int32_t settledAt;
} motion;
static struct
{
    bool active, sent;
    DemoStage commandStage;
    float target, origin;
    uint32_t enabledMs, sentMs, sequence;
    unsigned stable;
} yaw;
static uint32_t stageMs, pressMs;
static bool servoIssued, keyArmed, pressing;
static const uint16_t slots[] = {ARM_TRAY_FIRST_DEG, ARM_TRAY_SECOND_DEG, ARM_TRAY_THIRD_DEG};

const DemoView *ArmDemo_View(void) { return &view; }
bool ArmDemo_Active(void) { return view.stage != DEMO_OFF; }
bool ArmDemo_Moving(void) { return view.stage >= DEMO_CHECK && view.stage <= NEXT_SLOT; }

static void Enter(DemoStage next)
{
    view.stage = next;
    stageMs = HAL_GetTick();
    servoIssued = false;
    keyArmed = pressing = false;
    motion.request = FLAGS_Z;
    motion.axis = NULL;
    motion.first = true;
    motion.pending = motion.enabling = false;
    motion.arrived = motion.stable = 0;
}

void ArmDemo_Init(void)
{
    view = (DemoView){0};
    z = (Axis){.id = ROBOT_Z_ID};
    x = (Axis){.id = ROBOT_X_ID};
    yaw.active = false;
    Enter(ROBOT_POWERUP_DEMO ? DEMO_CHECK : DEMO_OFF);
    /* 旧示例只接受与原取放次序相符、同圈且全部在软限位内的示教点。 */
    if (ROBOT_POWERUP_DEMO &&
        (!ArmPhaseTargetAllowed(ROBOT_X_ID, ARM_HOME_X) ||
         !ArmPhaseTargetAllowed(ROBOT_X_ID, ARM_PICK_X) ||
         ARM_PICK_Z < ARM_Z_BOTTOM_PHASE ||
         !ArmPhaseTargetAllowed(ROBOT_Z_ID, ARM_PICK_Z) ||
         !ArmPhaseTargetAllowed(ROBOT_Z_ID, ARM_HOME_Z) ||
         !ArmPhaseTargetAllowed(ROBOT_Z_ID, ARM_CARRY_Z)))
        ArmDemo_Stop("示教点越界");
}

bool ArmDemo_Stop(const char *reason)
{
    if (!ArmDemo_Active() || view.stage == DEMO_FAULT) return true;
    bool ok = true;
    Servo_Hold();
    ZDT_CancelRequest();
    if (yaw.active && !DM_Stop()) ok = false;
    yaw.active = false;
    /* 只取消两轴的运动，保留升降保持力和夹持指令。 */
    if (view.stage != DEMO_CHECK)
    {
        if (ZDT_Stepper_Stop(ROBOT_Z_ID) != HAL_OK) ok = false;
        if (ZDT_Stepper_Stop(ROBOT_X_ID) != HAL_OK) ok = false;
    }
    view.failedStage = view.stage;
    view.fault = ok ? reason : "停机发送失败";
    Enter(DEMO_FAULT);
    return ok;
}

static bool Near(int32_t a, int32_t b, int32_t tolerance)
{
    return abs(a - b) <= tolerance;
}

static const char *CheckYaw(DmFeedback dm)
{
    if (dm.busFault || !dm.online || !dm.angleValid) return "达妙无反馈";
    if (!dm.positionMode) return "达妙需位置速度模式";
    if (dm.state > 1) return "达妙故障";
    if (dm.maxRad < -ARM_PICK_YAW_DEG * DEG_TO_RAD) return "达妙角度范围不足";
    /* 直接使用屏幕所示负角度，不把正角度猜成另一个圈次。容纳反馈量化误差。 */
    if (dm.positionRad < -360.2f * DEG_TO_RAD || dm.positionRad > 0.2f * DEG_TO_RAD)
        return "达妙超出负一圈";
    return NULL;
}

/* 全程用有符号绝对角。-90 到 -180 递减为顺时针，-270 到 -180 递增为逆时针。
 * CAN 位置速度模式第二个浮点数是速度上限，方向由目标与实际位置之差决定。 */
static const char *YawService(uint32_t now)
{
    DmFeedback dm = DM_Read();
    const char *error = CheckYaw(dm);
    if (error || !yaw.active) return error;
    if (!dm.state)
        return (!yaw.sent && now - yaw.enabledMs < 500u) ? NULL : "达妙失能";
    if (!yaw.sent || now - yaw.sentMs >= 10u)
    {
        if (!DM_Position(yaw.target, ARM_YAW_SPEED_DPS * DEG_TO_RAD)) return "达妙发送失败";
        yaw.sent = true;
        yaw.sentMs = now;
    }
    if (dm.sequence != yaw.sequence)
    {
        yaw.sequence = dm.sequence;
        float tolerance = ARM_YAW_TOL_DEG * DEG_TO_RAD;
        if ((yaw.target < yaw.origin && dm.positionRad > yaw.origin + 2 * tolerance) ||
            (yaw.target > yaw.origin && dm.positionRad < yaw.origin - 2 * tolerance))
            return "达妙方向不符";
        if (fabsf(dm.positionRad - yaw.target) <= tolerance)
        {
            if (yaw.stable < STABLE_READS) ++yaw.stable;
        }
        else
        {
            if (yaw.stable >= STABLE_READS && fabsf(dm.positionRad - yaw.target) > 2 * tolerance)
                return "达妙位置偏移";
            yaw.stable = 0;
        }
    }
    return NULL;
}

static bool YawAt(float degrees)
{
    float target = degrees * DEG_TO_RAD;
    if (!yaw.active || yaw.commandStage != view.stage)
    {
        DmFeedback dm = DM_Read();
        if (!yaw.active && !DM_Enable())
        {
            ArmDemo_Stop("达妙使能失败");
            return false;
        }
        yaw.active = true;
        yaw.commandStage = view.stage;
        yaw.origin = dm.positionRad;
        yaw.target = target;
        yaw.sequence = dm.sequence;
        yaw.enabledMs = HAL_GetTick();
        yaw.sent = false;
        yaw.stable = 0;
    }
    return yaw.sent && yaw.stable >= STABLE_READS;
}

static bool ServoAt(ServoId id, uint16_t angle)
{
    if (!servoIssued)
    {
        if (Servo_Move(id, angle) != HAL_OK)
        {
            ArmDemo_Stop(id == SERVO_GRIP ? "夹爪输出失败" : "料盘输出失败");
            return false;
        }
        servoIssued = true;
    }
    /* 无舵机反馈，等待插值和预留动作时间全部结束。 */
    return !Servo_Busy(id) && Servo_Commanded(id) == angle;
}

/* 每次只发一段相对实时位置的 FD。不能把 31 当作 36 的绝对脉冲，也不能
 * 对读数差取最短路。旧示例只接受同圈示教点和同圈反馈。 */
static bool AxisAt(Axis *axis, int32_t target)
{
    motion.axis = axis;
    if (!(axis->flags & ZDT_STATUS_ENABLED))
    {
        if (motion.enabling || axis->locked || motion.pending)
            ArmDemo_Stop(axis == &z ? "Z失能" : "X失能");
        else motion.request = ENABLE_AXIS;
        return false;
    }
    motion.enabling = false;
    int32_t error = target - axis->value;
    if (motion.pending)
    {
        int32_t travel = (axis->value - motion.start) * (motion.expected < 0 ? -1 : 1);
        if (travel < -ARM_POINT_TOL || travel > abs(motion.expected) + GUARD_COUNTS)
        {
            ArmDemo_Stop(axis == &z ? "Z方向或位移异常" : "X方向或位移异常");
            return false;
        }
        if (!Near(axis->value, motion.start + motion.expected, ARM_POINT_TOL) ||
            travel <= 0 || !(axis->flags & ZDT_STATUS_AT_TARGET))
        {
            motion.stable = 0;
            return false;
        }
        if (++motion.stable < 2) return false;
        motion.pending = false;
    }
    if (abs(error) <= ARM_POINT_TOL)
    {
        /* 初次上电已经在目标附近时未必有历史到位位。对同一位置复读三次。
         * 发过 FD 的动作必须先通过上面的位移和到位双重检查。 */
        if (!motion.arrived || !Near(axis->value, motion.settledAt, 24))
        {
            motion.settledAt = axis->value;
            motion.arrived = 0;
        }
        if (++motion.arrived < STABLE_READS) return false;
        axis->hold = target;
        axis->locked = true;
        return true;
    }
    motion.arrived = 0;
    axis->locked = false;
    motion.start = axis->value;
    /* 向界内取整，留出约一个脉冲余量。首段低速核对方向。 */
    uint32_t n = (uint32_t)(abs(error) - 24) * ZDT_PULSES_PER_REVOLUTION /
                 ZDT_POSITION_COUNTS_PER_REV;
    uint32_t maxPulses = motion.first ? 32u : ARM_JOG_FAST_PULSES;
    motion.pulses = (uint16_t)(n > maxPulses ? maxPulses : n);
    motion.expected = (int32_t)(motion.pulses * ZDT_POSITION_COUNTS_PER_REV /
                                ZDT_PULSES_PER_REVOLUTION);
    if (error < 0) motion.expected = -motion.expected;
    motion.request = STEP_AXIS;
    return false;
}

/* 每一轮都重新采两轴。任何换姿态、下降或换槽都在本轮反馈检查之后执行。 */
static void Advance(uint32_t now)
{
    if (view.stage == DEMO_CHECK)
    {
        const char *error = CheckYaw(DM_Read());
        if (error)
        {
            motion.stable = 0;
            if (now - stageMs >= ARM_POWER_WAIT_MS) ArmDemo_Stop(error);
            return;
        }
        if (++motion.stable >= STABLE_READS && now - stageMs >= 800u) Enter(HOME_Z);
        return;
    }
    if (z.locked && !Near(z.value, z.hold, GUARD_COUNTS))
    {
        ArmDemo_Stop("Z位置偏移");
        return;
    }
    if (x.locked && !Near(x.value, x.hold, GUARD_COUNTS))
    {
        ArmDemo_Stop("X位置偏移");
        return;
    }
    bool done = false;
    switch (view.stage)
    {
        case HOME_Z: done = AxisAt(&z, ARM_HOME_Z); break;
        case HOME_X: done = AxisAt(&x, ARM_HOME_X); break;
        case HOME_TRAY: done = ServoAt(SERVO_TRAY, slots[0]); break;
        case HOME_YAW: done = YawAt(ARM_HOME_YAW_DEG); break;
        case HOME_GRIP: done = ServoAt(SERVO_GRIP, ARM_GRIP_HALF_DEG); break;
        case LIFT_EMPTY:
        case LIFT_LOAD:
        case CLEAR_TRAY: done = AxisAt(&z, ARM_CARRY_Z); break;
        case APPROACH_PICK:
        case APPROACH_TRAY:
        {
            bool pick = view.stage == APPROACH_PICK;
            if (!Near(z.value, ARM_CARRY_Z, ARM_POINT_TOL))
            {
                ArmDemo_Stop("未到转运高度");
                return;
            }
            bool turned = YawAt(pick ? ARM_PICK_YAW_DEG : ARM_DROP_YAW_DEG);
            if (view.stage == DEMO_FAULT) return;
            bool aligned = AxisAt(&x, pick ? ARM_PICK_X : ARM_DROP_X);
            done = aligned && turned;
            break;
        }
        case LOWER_PICK:
        case LOWER_TRAY:
        {
            bool pick = view.stage == LOWER_PICK;
            if (!Near(x.value, pick ? ARM_PICK_X : ARM_DROP_X, ARM_POINT_TOL) ||
                yaw.stable < STABLE_READS)
            {
                ArmDemo_Stop("水平未对齐");
                return;
            }
            done = AxisAt(&z, pick ? ARM_PICK_Z : ARM_DROP_Z);
            break;
        }
        case GRASP: done = ServoAt(SERVO_GRIP, 0u); break;
        case DROP_LOAD:
            done = ServoAt(SERVO_GRIP, ARM_GRIP_HALF_DEG);
            if (done) ++view.loaded;
            break;
        case NEXT_SLOT:
            if (view.loaded >= 3u) { Enter(DEMO_FULL); return; }
            if (!Near(z.value, ARM_CARRY_Z, ARM_POINT_TOL))
            {
                ArmDemo_Stop("未到转运高度");
                return;
            }
            done = ServoAt(SERVO_TRAY, slots[view.loaded]);
            break;
        case DEMO_READY:
            if (pressing && now - pressMs >= 1200u) Enter(LIFT_EMPTY);
            return;
        case DEMO_FULL: return;
        default: ArmDemo_Stop("动作状态异常"); return;
    }
    if (done) Enter((DemoStage)(view.stage + 1));
}

static void ReadFailure(const char *reason)
{
    if (view.stage != DEMO_CHECK || HAL_GetTick() - stageMs >= ARM_POWER_WAIT_MS)
        ArmDemo_Stop(reason);
    else
    {
        motion.stable = 0;
        motion.request = FLAGS_Z;
    }
}

static void PollBus(uint32_t now)
{
    Axis *axis = motion.axis;
    HAL_StatusTypeDef status;
    uint16_t value;
    switch (motion.request)
    {
        case FLAGS_Z:
        case FLAGS_X:
            axis = motion.request == FLAGS_Z ? &z : &x;
            status = ZDT_PollFlags(axis->id, &axis->flags);
            if (status == HAL_BUSY) return;
            if (status != HAL_OK) { ReadFailure(axis == &z ? "Z状态读取失败" : "X状态读取失败"); return; }
            if (axis->flags & (ZDT_STATUS_STALL | ZDT_STATUS_STALL_PROTECTION))
            {
                ArmDemo_Stop(axis == &z ? "Z堵转" : "X堵转");
                return;
            }
            if ((axis->locked || (motion.axis == axis && motion.pending)) &&
                !(axis->flags & ZDT_STATUS_ENABLED))
            {
                ArmDemo_Stop(axis == &z ? "Z失能" : "X失能");
                return;
            }
            motion.request = axis == &z ? PHASE_Z : PHASE_X;
            break;
        case PHASE_Z:
        case PHASE_X:
            axis = motion.request == PHASE_Z ? &z : &x;
            status = ArmEncoder_Poll(axis->id);
            if (status == HAL_BUSY) return;
            if (status != HAL_OK || !ArmEncoder_Get(axis->id, &value))
            {
                ReadFailure(axis == &z ? "Z编码读取失败" : "X编码读取失败");
                return;
            }
            axis->value = value;
            if (!ArmPositionAllowed(axis->id, value, 0))
            {
                ArmDemo_Stop(axis == &z ? "Z单圈越界" : "X单圈越界");
                return;
            }
            if (axis == &z) motion.request = FLAGS_X;
            else
            {
                motion.request = FLAGS_Z;
                Advance(now);
            }
            break;
        case ENABLE_AXIS:
            status = ZDT_PollEnable(axis->id);
            if (status == HAL_BUSY) return;
            if (status != HAL_OK && status != HAL_TIMEOUT) { ArmDemo_Stop("轴使能失败"); return; }
            motion.enabling = true;
            motion.request = FLAGS_Z;
            break;
        case STEP_AXIS:
            status = ZDT_PollJog(axis->id, motion.expected > 0 ? ZDT_MOTOR_DIR_CW : ZDT_MOTOR_DIR_CCW,
                                 motion.pulses);
            if (status == HAL_BUSY) return;
            /* 只等实际位移和到位反馈。若驱动没有接收应答，也绝不重发相对指令。 */
            if (status != HAL_OK && status != HAL_TIMEOUT)
            {
                ArmDemo_Stop(axis == &z ? "Z运动回包异常" : "X运动回包异常");
                return;
            }
            motion.pending = true;
            motion.first = false;
            motion.stable = 0;
            motion.request = FLAGS_Z;
            break;
    }
}

void ArmDemo_Poll(bool monitorBusy)
{
    uint32_t now = HAL_GetTick();
    uint8_t key = GPIO_ReadKeys();
    if (!ArmDemo_Active()) return;
    if (view.stage == DEMO_FAULT)
    {
        if (!key) keyArmed = true;
        if (keyArmed && key == KEY_STOP) Enter(DEMO_OFF);
        return;
    }
    if ((key & KEY_STOP) || (view.stage == DEMO_CHECK && key))
    {
        ArmDemo_Stop("按键停止");
        return;
    }
    if (view.stage == DEMO_CHECK)
    {
        if (now - stageMs > ARM_POWER_WAIT_MS + 300u)
        {
            ArmDemo_Stop("上电检查超时");
            return;
        }
    }
    else
    {
        const char *reason = YawService(now);
        if (reason) { ArmDemo_Stop(reason); return; }
        if (ArmDemo_Moving() && now - stageMs >= ARM_STAGE_LIMIT_MS)
        {
            ArmDemo_Stop("动作等待超时");
            return;
        }
    }
    if (view.stage == DEMO_READY)
    {
        if (!key) { keyArmed = true; pressing = false; }
        else if (key != KEY_RUN) { keyArmed = false; pressing = false; }
        else if (keyArmed)
        {
            if (!pressing) { pressing = true; pressMs = now; }
        }
    }
    if (!monitorBusy) PollBus(now);
}
