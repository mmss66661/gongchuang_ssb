#include "arm_calibration.h"
#include "arm_encoder.h"
#include "kinematics.h"
#include "arm_travel.h"
#include "calibration_store.h"
#include "gpio.h"
#include "zdt_stepper.h"
#include <stdlib.h>

#define KEY_UP          (1u << 0)  /* K1 */
#define KEY_DOWN        (1u << 1)  /* K2 */
#define KEY_OUT         (1u << 2)  /* K3 */
#define KEY_IN          (1u << 3)  /* K4 */
#define KEY_PLUS        (1u << 4)  /* K5 */
#define KEY_MINUS       (1u << 5)  /* K6 */
#define KEY_OK          (1u << 6)  /* K7 */
#define KEY_BACK        (1u << 7)  /* K8 */
#define JOG_DELAY_MS    160u
#define SETTLE_MS       200u
#define JOG_NOISE        32   /* 编码计数，与取点稳定判据一致 */
#define JOG_STABLE_MS    35u
#define JOG_FINE_MS     220u  /* 首步后留出松键微调的时间 */
#define READ_PERIOD_MS  20u
#define MAX_MM_TENTHS   9999
#define SERVO_SAVE_MS   1200u
#define GRIP_CLEAR_MS   2000u

ArmAxis lift = ARM_LIFT_DEFAULT;
ArmAxis reach = ARM_REACH_DEFAULT;

static CalView view;
static struct
{
    uint8_t raw, gesture;
    bool locked, repeated;
    uint32_t changedMs, pressedMs, repeatMs;
} keys;

typedef enum { READ_FLAGS, READ_COUNTS, JOG, ENABLE_MOTOR, CAPTURE_PHASE, VERIFY_CAPTURE } Transaction;
static Transaction transaction;
static int64_t lowCounts, anchorCounts, stepStart;
static int64_t lowOffset, calibrationOffset;
static int32_t capturedPosition;
static uint32_t stableSince, lastStepMs, lastReadMs;
static uint8_t direction;
static uint16_t pulses;
static bool captureRequested;
static bool verifyJog, verifyEnable;
static struct
{
    int32_t expected;
    bool atTarget;
} step;
static uint8_t referenced;
static uint8_t autoCadAxes;
static ArmAxis savedLift, savedReach;
static bool limitXSaved;
const CalView *Calibration_View(void)
{
    return &view;
}

bool Calibration_Active(void)
{
    return view.page != CAL_OFF;
}

static bool IsJogPage(void)
{
    return view.page == CAL_LOW || view.page == CAL_HIGH || view.page == CAL_REFERENCE ||
           view.page == CAL_CAD_REFERENCE;
}

void Calibration_Init(void)
{
    view = (CalView){.page = CAL_OFF};
    lift = (ArmAxis)ARM_LIFT_DEFAULT;
    reach = (ArmAxis)ARM_REACH_DEFAULT;
    savedLift = lift;
    savedReach = reach;
    CalibrationStore_Load(&savedLift, &savedReach);
    ArmEncoder_Init();
    referenced = 0;
    autoCadAxes = (1u << lift.address) | (1u << reach.address);
    limitXSaved = CalibrationStore_HasLimitX() &&
                  isfinite(savedReach.minMm) && isfinite(savedReach.maxMm) &&
                  savedReach.minMm < savedReach.maxMm &&
                  isfinite(savedReach.mmPerRev) && savedReach.mmPerRev != 0.0f;
    if (limitXSaved)
    {
        /* Flash 有限位标定：X 轴不再自动按 CAD 配对，等待内端回零或手动对齐。 */
        reach = savedReach;
        reach.zeroMm = NAN;
        autoCadAxes &= ~(1u << ROBOT_X_ID);
    }
    keys.locked = true; /* 上电后必须先松开全部按键。 */
}

/* 硬限位会越过固定软限位几毫米，此时单圈相位可能落到旧的分界另一侧。
 * 用内端硬限位（紧邻 look 位）和当前 0x36 计数关系选 look 位所在圈次，
 * 得到两者共用的参考偏移：position = counts + offset。 */
static bool XLimitOffset(int64_t counts, uint16_t phase, int64_t *offset)
{
    int64_t c = ((int64_t)phase - counts) % (int64_t)ZDT_POSITION_COUNTS_PER_REV;
    if (c < 0) c += ZDT_POSITION_COUNTS_PER_REV;
    int64_t base = (int64_t)ARM_LOOK_X_PHASE - c;
    int64_t best = base;
    int64_t bestDistance = llabs(best - counts);
    for (int k = -2; k <= 2; ++k)
    {
        int64_t candidate = base + (int64_t)k * (int64_t)ZDT_POSITION_COUNTS_PER_REV;
        int64_t distance = llabs(candidate - counts);
        if (distance < bestDistance)
        {
            best = candidate;
            bestDistance = distance;
        }
    }
    if (bestDistance > 16384) return false;
    *offset = (int64_t)ARM_LOOK_X_POS - best;
    return true;
}

static bool ApplyXAxis(const ArmAxis *axis, int64_t counts, int64_t offset, bool save)
{
    if (!axis || axis->address != ROBOT_X_ID ||
        !isfinite(axis->minMm) || !isfinite(axis->maxMm) ||
        !(axis->minMm < axis->maxMm) ||
        !isfinite(axis->mmPerRev) || axis->mmPerRev == 0.0f ||
        !isfinite(axis->zeroMm))
        return false;
    if (save && !CalibrationStore_SaveLimitX(axis)) return false;
    ArmAxis next = *axis;
    next.rpm = next.rpm > 0 ? next.rpm : 60u;
    reach = next;
    savedReach = next;
    ArmEncoder_SetReference(ROBOT_X_ID, offset);
    referenced |= 1u << ROBOT_X_ID;
    autoCadAxes &= ~(1u << ROBOT_X_ID);
    limitXSaved = true;
    return true;
}

bool Calibration_XLimitSaved(void)
{
    return limitXSaved;
}

bool Calibration_ApplyXLimit(const ArmAxis *axis,
                             int64_t innerCounts, uint16_t innerPhase,
                             int64_t outerCounts, uint16_t outerPhase, bool save)
{
    int64_t offset;
    if (!XLimitOffset(innerCounts, innerPhase, &offset)) return false;
    int64_t innerPosition = innerCounts + offset;
    int64_t outerPosition = outerCounts + offset;
    if (!(innerPosition > outerPosition) ||
        outerPosition < (int64_t)ArmTravelMin(ROBOT_X_ID) - 16384 ||
        innerPosition > (int64_t)ArmTravelMax(ROBOT_X_ID) + 16384 ||
        !ArmPhaseMatches(outerPosition, outerPhase, ARM_POINT_TOL))
        return false;
    return ApplyXAxis(axis, innerCounts, offset, save);
}

bool Calibration_AlignSavedXLimit(int64_t counts, uint16_t phase)
{
    if (!limitXSaved || !isfinite(savedReach.minMm) ||
        !isfinite(savedReach.maxMm) || !isfinite(savedReach.mmPerRev) ||
        savedReach.mmPerRev == 0.0f)
        return false;
    int64_t offset;
    if (!XLimitOffset(counts, phase, &offset)) return false;
    float sInner = ArmMotorCoordinate(ROBOT_X_ID, savedReach.minMm);
    if (!isfinite(sInner)) return false;
    ArmAxis axis = savedReach;
    axis.zeroMm = sInner - (float)counts * axis.mmPerRev /
                  (float)ZDT_POSITION_COUNTS_PER_REV;
    return ApplyXAxis(&axis, counts, offset, false);
}

static void Page(CalPage page)
{
    if (view.page == CAL_SERVO) Servo_Hold();
    view.servoPreview = false;
    view.newCalibration = false;
    view.page = page;
    view.notice = NULL;
    view.positionValid = false;
    view.faultCommand = 0;
    captureRequested = false;
    verifyJog = false;
    verifyEnable = false;
    transaction = READ_FLAGS;
    keys.locked = true;
    keys.gesture = 0;
}

static bool StopJog(void)
{
    bool ok = true;
    if (view.moving)
    {
        ok = ZDT_Stepper_Stop(view.axis->address) == HAL_OK;
        view.moving = false;
        view.jogRpm = 0;
    }
    else if (IsJogPage()) ZDT_CancelRequest();
    view.positionValid = false;
    verifyJog = false;
    captureRequested = false;
    transaction = READ_FLAGS;
    return ok;
}

bool Calibration_Abort(void)
{
    bool ok = StopJog();
    Page(CAL_OFF);
    return ok;
}

static void Fault(const char *message)
{
    bool stopped = StopJog();
    Page(CAL_FAULT);
    view.notice = stopped ? message : "停机发送失败";
}

static void MotorFault(uint8_t command, int data, const char *message)
{
    /* 停机也会使用同一串口，先保留造成中断的命令和原始回包。 */
    Fault(message);
    view.faultCommand = command;
    view.faultData = data;
}

static void CommunicationFault(uint8_t id, HAL_StatusTypeDef status)
{
    static const uint8_t functions[] = {0x3a, 0x36, 0xfd, 0xf3, 0x31, 0x36};
    uint8_t command = functions[transaction];
    int data = -1;
    const char *message = "回包异常";
    if (status == HAL_TIMEOUT)
    {
        message = command == 0x31 || command == 0x36 ? "编码读取超时" : "状态读取超时";
    }
    else if (zdt_dbg_last_reply[0] == id && zdt_dbg_last_reply[1] == command &&
             zdt_dbg_last_reply[3] == 0x6bu && (transaction == JOG || transaction == ENABLE_MOTOR))
    {
        data = zdt_dbg_last_reply[2];
        switch (data)
        {
            case 0x12: case 0x22: message = "零点或限位触发"; break;
            case 0xe2: message = "参数或保护状态异常"; break;
            case 0xee: message = "命令格式错误"; break;
            default: message = "控制应答异常"; break;
        }
    }
    else if (transaction == JOG)
    {
        if (zdt_dbg_last_hal_status != HAL_OK) message = "点动发送失败";
        else if (zdt_dbg_last_reply[0] == id && zdt_dbg_last_reply[1] == command)
            message = "点动回包校验失败";
        else message = "点动串口接收异常";
    }
    MotorFault(command, data, message);
}

static void SelectAxis(ArmAxis *axis)
{
    view.axis = axis;
    view.enabled = false;
    ArmAxis saved = axis == &lift ? savedLift : savedReach;
    view.candidate = isfinite(saved.minMm) ? saved : *axis;
    if (isfinite(view.candidate.mmPerRev) && isfinite(view.candidate.minMm) &&
        isfinite(view.candidate.maxMm))
        Page(CAL_EXISTING);
    else Page(CAL_LOW);
}

static void Confirm(void)
{
    switch (view.page)
    {
        case CAL_EXISTING:
            Page(view.newCalibration ? CAL_LOW : CAL_REFERENCE);
            break;
        case CAL_LOW:
        case CAL_HIGH:
        case CAL_REFERENCE:
        case CAL_CAD_REFERENCE:
            /* 等下一次完整的状态、位置回包，拒绝上次屏幕刷新的旧数值。 */
            captureRequested = true;
            break;
        case CAL_LOW_MM:
            view.candidate.minMm = view.tenthsMm / 10.0f;
            if (!isfinite(ArmMotorCoordinate(view.axis->address, view.candidate.minMm)))
            {
                view.notice = "半径过小";
                return;
            }
            Page(CAL_HIGH);
            break;
        case CAL_HIGH_MM:
        {
            float span = view.tenthsMm / 10.0f - view.candidate.minMm;
            if (span < 1.0f)
            {
                view.notice = "上限需大于下限";
                break;
            }
            int64_t delta = view.counts - lowCounts;
            if (llabs(delta) < ZDT_POSITION_COUNTS_PER_REV / 100)
            {
                Fault("两点过近请重标");
                break;
            }
            view.candidate.maxMm = view.tenthsMm / 10.0f;
            KinScale fit;
            uint8_t id = view.axis->address;
            if (!Kin_FitScale(lowCounts, ArmMotorCoordinate(id, view.candidate.minMm),
                              view.counts, ArmMotorCoordinate(id, view.candidate.maxMm),
                              ZDT_POSITION_COUNTS_PER_REV, &fit) ||
                fit.mmPerRev * ArmTravelDirection(id) <= 0)
            {
                Fault("两点方向不符");
                break;
            }
            view.candidate.mmPerRev = fit.mmPerRev;
            view.candidate.zeroMm = fit.interceptMm;
            Page(CAL_REVIEW);
            break;
        }
        case CAL_REVIEW:
            if (!CalibrationStore_Save(&view.candidate))
            {
                Fault("保存失败");
                break;
            }
            *view.axis = view.candidate;
            if (view.axis == &lift) savedLift = lift;
            else savedReach = reach;
            ArmEncoder_SetReference(view.axis->address, calibrationOffset);
            referenced |= 1u << view.axis->address;
            autoCadAxes &= ~(1u << view.axis->address);
            Page(CAL_DONE);
            view.notice = "标定已保存";
            break;
        case CAL_DONE:
        case CAL_FAULT:
            Page(CAL_SELECT);
            break;
        default:
            break;
    }
}

static void PositionRead(int64_t counts, uint32_t now)
{
    if (!view.positionValid || llabs(counts - anchorCounts) > JOG_NOISE)
    {
        anchorCounts = counts;
        stableSince = now;
    }
    view.counts = counts;
    view.positionValid = true;
    lastReadMs = now;
    if (!captureRequested || view.moving) return;
    if (now - stableSince < SETTLE_MS) return;
    transaction = CAPTURE_PHASE;
}

static void FinishCapture(int64_t counts)
{
    uint8_t id = view.axis->address;
    int64_t offset = capturedPosition - counts;
    captureRequested = false;
    if (view.page == CAL_CAD_REFERENCE)
    {
        ArmAxis axis = *view.axis;
        if (!ArmCadFit(&axis, capturedPosition, counts))
        {
            Fault("CAD基准超出范围");
            return;
        }
        *view.axis = axis;
        autoCadAxes |= 1u << id;
        ArmEncoder_SetReference(id, offset);
        referenced |= 1u << id;
        Page(CAL_DONE);
        view.notice = "CAD基准已对齐";
    }
    else if (view.page == CAL_REFERENCE)
    {
        autoCadAxes &= ~(1u << id);
        *view.axis = view.candidate;
        view.axis->zeroMm = ArmMotorCoordinate(view.axis->address, view.axis->minMm) -
                            (float)counts * view.axis->mmPerRev / ZDT_POSITION_COUNTS_PER_REV;
        ArmEncoder_SetReference(id, offset);
        referenced |= 1u << view.axis->address;
        Page(CAL_DONE);
        view.notice = "基准已对齐";
    }
    else if (view.page == CAL_LOW)
    {
        lowCounts = counts;
        lowOffset = offset;
        view.tenthsMm = 0;
        Page(CAL_LOW_MM);
    }
    else
    {
        if (llabs(offset - lowOffset) > ARM_POINT_TOL)
        {
            Fault("基准变化 请重标");
            return;
        }
        calibrationOffset = offset;
        view.counts = counts;
        view.tenthsMm = (int32_t)lroundf(view.candidate.minMm * 10);
        Page(CAL_HIGH_MM);
    }
}

bool Calibration_CadPending(uint8_t id)
{
    if (id != ROBOT_X_ID && id != ROBOT_Z_ID) return false;
    if (!(autoCadAxes & (1u << id)) || ArmEncoder_HasReference(id)) return false;
    ZDT_Feedback fb = ZDT_GetFeedback(id);
    uint8_t required = ZDT_STATUS_ENABLED | ZDT_STATUS_AT_TARGET;
    return fb.online && (fb.flags & required) == required && !(fb.flags & ZDT_STATUS_STALL_PROTECTION);
}

/* 监测时隙连续读 36/31/36，上电静止时自动配对。保留 Flash 中的人工标定。 */
HAL_StatusTypeDef Calibration_PollCadReference(uint8_t id, bool start)
{
    enum { BEFORE_PHASE, READ_PHASE, AFTER_PHASE };
    static uint8_t stage;
    static int64_t firstCounts;
    static int32_t position;
    static uint16_t phaseValue;
    if (start) stage = BEFORE_PHASE;

    if (stage == READ_PHASE)
    {
        HAL_StatusTypeDef status = ArmEncoder_Poll(id);
        if (status != HAL_OK) return status;
        if (!ArmEncoder_Get(id, &phaseValue))
            return HAL_ERROR;
        stage = AFTER_PHASE;
        return HAL_BUSY;
    }

    int64_t counts;
    HAL_StatusTypeDef status = ZDT_PollPosition(id, &counts);
    if (status != HAL_OK) return status;
    if (stage == BEFORE_PHASE)
    {
        firstCounts = counts;
        stage = READ_PHASE;
        return HAL_BUSY;
    }

    ArmAxis *axis = id == ROBOT_X_ID ? &reach : &lift;
    if (!Calibration_CadPending(id) || llabs(counts - firstCounts) > JOG_NOISE ||
        !ArmCadPosition(id, phaseValue, counts, &position) ||
        !ArmCadFit(axis, position, counts)) return HAL_ERROR;
    ArmEncoder_SetReference(id, position - counts);
    referenced |= 1u << id;
    return HAL_OK;
}

static void HandleFlags(uint8_t flags, uint32_t now)
{
    view.enabled = (flags & ZDT_STATUS_ENABLED) != 0;
    if (flags & ZDT_STATUS_STALL_PROTECTION)
    {
        MotorFault(0x3a, flags, "堵转保护已触发");
        return;
    }
    if ((view.moving || view.page == CAL_HIGH || verifyEnable) && !view.enabled)
    {
        MotorFault(0x3a, flags, verifyEnable ? "使能未确认" : "电机失能");
        return;
    }
    verifyEnable = false;
    lastReadMs = now;
    if (captureRequested && !view.enabled)
    {
        captureRequested = false;
        transaction = ENABLE_MOTOR;
        return;
    }
    /* 普通查看不读 36。只有明确长按点动或 K7 采集毫米标定点时，
     * 才需要原有的机械行程反馈，不能用单圈角度替代软限位。 */
    if (!view.moving && !captureRequested) return;
    step.atTarget = (flags & ZDT_STATUS_AT_TARGET) != 0;
    transaction = READ_COUNTS;
}

/* 02 只表示驱动收到了指令。没有及时收到应答时同样检查 3A 和 31，
 * 等待实际位移，绝不因应答丢失重发相对指令。 */
static bool StepComplete(int64_t counts, uint32_t now)
{
    int64_t delta;
    if (view.axis && ArmEncoder_HasReference(view.axis->address))
        delta = counts - stepStart;
    else
        /* 尚未绑定 0x36 多圈零点时，单圈读数可能跨过 0/65535，按最短有符号差值计算位移。 */
        delta = (int32_t)(int16_t)(uint16_t)(counts - stepStart);
    int64_t travel = step.expected > 0 ? delta : -delta;
    int32_t expected = abs(step.expected);
    /* 确认反馈在正确方向上已经稳定，然后按实际位置重新裁剪下一步。 */
    int32_t minimum = expected < 2 * JOG_NOISE ? (expected + 1) / 2 : JOG_NOISE;
    if (travel < minimum || now - stableSince < JOG_STABLE_MS) return false;
    return step.atTarget || travel >= expected;
}

static void ScheduleStep(int32_t position, uint32_t now)
{
    uint8_t id = view.axis->address;
    /* 已绑定多圈 0x36 基准时执行精确软限位；未绑定时允许自由点动以便移到归位点标定。 */
    uint32_t remaining = ArmEncoder_HasReference(id)
                       ? ArmRemainingPulses(id, position, direction)
                       : ZDT_PULSES_PER_REVOLUTION;
    if (!remaining)
    {
        /* 到端点只锁住本次按键，松开即可反向，不退出当前取点页。 */
        bool towardEnd = (direction == ZDT_MOTOR_DIR_CW) == (ArmTravelDirection(id) > 0);
        keys.locked = true;
        if (!StopJog()) Fault("停机发送失败");
        else if (!towardEnd) view.notice = "已到限位 可反向";
        else view.notice = id == ROBOT_Z_ID ? "已到上限 可反向" : "已到外端 可反向";
        return;
    }
    if (verifyJog && !StepComplete(position, now)) return;
    if (pulses && pulses <= ARM_JOG_FINE_PULSES && now - lastStepMs < JOG_FINE_MS) return;

    /* 每一步都按新读数裁剪，快速段不占用最后一个低速段。 */
    uint32_t next;
    if (!pulses) next = ARM_JOG_FINE_PULSES;
    else if (pulses <= ARM_JOG_FINE_PULSES || remaining <= 2u * ARM_JOG_APPROACH_PULSES)
        next = ARM_JOG_APPROACH_PULSES;
    else
    {
        next = remaining - ARM_JOG_APPROACH_PULSES;
        if (next > ARM_JOG_FAST_PULSES) next = ARM_JOG_FAST_PULSES;
    }
    pulses = (uint16_t)(next > remaining ? remaining : next);
    view.jogRpm = ArmJogRpm(id, pulses);
    verifyJog = false;
    stepStart = position;
    transaction = JOG;
}

static void ServiceAxis(uint32_t now)
{
    uint8_t id = view.axis->address;
    HAL_StatusTypeDef status;
    uint8_t flags;
    uint16_t phase;
    int32_t position;
    int64_t counts;
    switch (transaction)
    {
        case READ_FLAGS:
            if (!captureRequested && !view.moving && !verifyEnable &&
                now - lastReadMs < READ_PERIOD_MS) return;
            status = ZDT_PollFlags(id, &flags);
            if (status != HAL_OK) break;
            HandleFlags(flags, now);
            break;
        case READ_COUNTS:
            if (view.moving && !ArmEncoder_HasReference(id))
            {
                status = ArmEncoder_Poll(id);
                if (status == HAL_BUSY) return;
                if (status != HAL_OK || !ArmEncoder_Get(id, &phase))
                {
                    MotorFault(0x31, -1, "单圈读取失败");
                    return;
                }
                position = phase;
                transaction = READ_FLAGS;
                PositionRead(position, now);
                ScheduleStep(position, now);
                return;
            }
            status = ZDT_PollPosition(id, &counts);
            if (status != HAL_OK) break;
            transaction = READ_FLAGS;
            PositionRead(counts, now);
            if (view.moving)
            {
                if (!ArmEncoder_UnwrappedPosition(id, counts, &position))
                {
                    MotorFault(0x36, -1, "多圈基准丢失");
                    return;
                }
                ScheduleStep(position, now);
            }
            break;
        case CAPTURE_PHASE:
            status = ArmEncoder_Poll(id);
            if (status != HAL_OK) break;
            if (!ArmEncoder_Get(id, &phase) || !ArmPhasePosition(id, phase, &capturedPosition))
            {
                MotorFault(0x31, -1, "单圈越界");
                return;
            }
            transaction = VERIFY_CAPTURE;
            break;
        case VERIFY_CAPTURE:
            status = ZDT_PollPosition(id, &counts);
            if (status != HAL_OK) break;
            if (llabs(counts - view.counts) <= JOG_NOISE) FinishCapture(counts);
            else
            {
                transaction = READ_FLAGS;
                view.positionValid = false;
            }
            break;
        case ENABLE_MOTOR:
            status = ZDT_PollEnable(id);
            if (status == HAL_OK || status == HAL_TIMEOUT)
            {
                verifyEnable = true;
                transaction = READ_FLAGS;
                view.positionValid = false;
                view.notice = NULL;
                return;
            }
            break;
        case JOG:
            status = ZDT_PollJog(id, direction, pulses);
            if (status == HAL_OK || status == HAL_TIMEOUT)
            {
                int32_t count = (int32_t)((uint32_t)pulses * ZDT_POSITION_COUNTS_PER_REV /
                                          ZDT_PULSES_PER_REVOLUTION);
                step.expected = direction == ZDT_MOTOR_DIR_CW ? count : -count;
                verifyJog = true;
                lastStepMs = now;
                transaction = READ_FLAGS;
                return;
            }
            break;
        default:
            Fault("通信异常");
            return;
    }
    if (status != HAL_OK && status != HAL_BUSY) CommunicationFault(id, status);
}

static void BeginJog(uint32_t now, uint8_t motorDirection)
{
    if (!view.enabled || now - lastReadMs > 150u || captureRequested || verifyEnable)
    {
        keys.locked = true;
        return;
    }
    /* 完成已经发出的读请求，再从最新位置点动。取消在途查询可能残留半个应答。 */
    view.notice = NULL;
    view.moving = true;
    direction = motorDirection;
    pulses = 0;
}

static void ChangeNumber(int32_t step)
{
    int32_t value = view.tenthsMm + (keys.gesture == KEY_PLUS ? step : -step);
    if (value < 0) value = 0;
    if (value > MAX_MM_TENTHS) value = MAX_MM_TENTHS;
    view.tenthsMm = value;
    view.notice = NULL;
}

/* 只加载数据，不发送 PWM。空白档先沿用当前指令，避免试转时跳回端点。 */
static void SelectServoPoint(ServoPoint point)
{
    Page(CAL_SERVO);
    ServoId id = Servo_ForPoint(point);
    view.servoPoint = point;
    view.servoAngle = CalibrationStore_GetAngle(point);
    if (view.servoAngle == SERVO_UNSET) view.servoAngle = Servo_Commanded(id);
    if (view.servoAngle == SERVO_UNSET)
        view.servoAngle = id == SERVO_GRIP ? 0u : ARM_TRAY_MAX_DEG / 2u;
}

static void PreviewServo(void)
{
    ServoId id = Servo_ForPoint(view.servoPoint);
    view.servoPreview = Servo_Move(id, view.servoAngle) == HAL_OK;
    view.notice = view.servoPreview ? NULL : "舵机输出失败";
}

static void AdjustServo(uint8_t key, int stepSize)
{
    int next = view.servoAngle + (key == KEY_PLUS ? stepSize : -stepSize);
    if (!Servo_InRange(Servo_ForPoint(view.servoPoint), next))
    {
        view.notice = "已到角度限位";
        return;
    }
    view.servoAngle = (uint16_t)next;
    view.notice = NULL;
    if (view.servoPreview) PreviewServo();
}

static void SaveServo(void)
{
    ServoPoint point = view.servoPoint;
    ServoId id = Servo_ForPoint(point);
    if (!view.servoPreview || Servo_Commanded(id) != view.servoAngle || Servo_Busy(id))
    {
        view.notice = "先试转并等停稳";
        return;
    }
    if (id == SERVO_TRAY)
    {
        for (unsigned i = TRAY_FIRST; i <= TRAY_THIRD; ++i)
            if (i != (unsigned)point && CalibrationStore_GetAngle((ServoPoint)i) == view.servoAngle)
            {
                view.notice = "槽位角度重复";
                return;
            }
    }
    view.notice = CalibrationStore_SaveAngle(point, view.servoAngle) ? "标定已保存" : "保存失败";
}

static void SingleTap(uint8_t key)
{
    if (view.page == CAL_GRIP_CLEAR)
    {
        if (key == KEY_BACK) Page(CAL_SERVO);
        else if (key == KEY_OK)
        {
            bool cleared = CalibrationStore_ClearGrip();
            Page(CAL_SERVO);
            if (cleared)
            {
                view.servoPoint = GRIP_OPEN;
                view.servoAngle = 0;
            }
            view.notice = cleared ? "夹爪已清空" : "清空失败";
        }
    }
    else if (key == KEY_BACK)
    {
        if (view.page == CAL_OFF) Page(CAL_SELECT);
        else if (view.page == CAL_SELECT) Page(CAL_OFF);
        else if (!StopJog()) Fault("停机发送失败");
        else Page(CAL_SELECT);
    }
    else if (view.page == CAL_SELECT && (key == KEY_PLUS || key == KEY_MINUS))
        SelectServoPoint(key == KEY_PLUS ? GRIP_OPEN : TRAY_FIRST);
    else if (view.page == CAL_SERVO)
    {
        if (key == KEY_UP || key == KEY_DOWN)
        {
            bool tray = Servo_ForPoint(view.servoPoint) == SERVO_TRAY;
            int first = tray ? TRAY_FIRST : GRIP_OPEN;
            int last = tray ? TRAY_THIRD : GRIP_TIGHT;
            int next = (int)view.servoPoint + (key == KEY_UP ? -1 : 1);
            SelectServoPoint((ServoPoint)(next < first ? last : next > last ? first : next));
        }
        else if (key == KEY_PLUS || key == KEY_MINUS) AdjustServo(key, 1);
        else if (key == KEY_OK) PreviewServo();
    }
    else if ((view.page == CAL_LOW && key == KEY_PLUS) ||
             (view.page == CAL_EXISTING && key == KEY_MINUS))
        Page(CAL_CAD_REFERENCE);
    else if (key == KEY_OK) Confirm();
    else if (key == KEY_PLUS || key == KEY_MINUS)
    {
        if (view.page == CAL_EXISTING) view.newCalibration = !view.newCalibration;
        else if (view.page == CAL_LOW_MM || view.page == CAL_HIGH_MM) ChangeNumber(1);
    }
}

static ArmAxis *KeyAxis(uint8_t key)
{
    if (key == KEY_UP || key == KEY_DOWN) return &lift;
    if (key == KEY_OUT || key == KEY_IN) return &reach;
    return NULL;
}

static void Held(uint32_t now)
{
    uint32_t duration = now - keys.pressedMs;
    uint8_t key = keys.gesture;
    if (view.page == CAL_SERVO)
    {
        if (key == KEY_OUT && Servo_ForPoint(view.servoPoint) == SERVO_GRIP &&
            duration >= GRIP_CLEAR_MS)
        {
            /* K3 只打开确认页。Page 要求先松键，再单独按 K7 才写入。 */
            Page(CAL_GRIP_CLEAR);
        }
        else if (key == KEY_OK && !keys.repeated && duration >= SERVO_SAVE_MS)
        {
            keys.repeated = true;
            SaveServo();
        }
        else if ((key == KEY_PLUS || key == KEY_MINUS) && duration >= 400u &&
                 now - keys.repeatMs >= 40u)
        {
            keys.repeated = true;
            keys.repeatMs = now;
            AdjustServo(key, 1);
        }
        return;
    }
    if ((view.page == CAL_LOW_MM || view.page == CAL_HIGH_MM) &&
        (key == KEY_PLUS || key == KEY_MINUS))
    {
        if (duration < 450u || now - keys.repeatMs < 75u) return;
        keys.repeated = true;
        keys.repeatMs = now;
        ChangeNumber(duration < 1000u ? 1 : (duration < 2500u ? 10 : 100));
    }
    else if (IsJogPage() && KeyAxis(key) == view.axis && !view.moving &&
             duration >= JOG_DELAY_MS)
    {
        /* Z 正转上升，X 反转伸出。 */
        BeginJog(now, key == KEY_UP || key == KEY_IN ? ZDT_MOTOR_DIR_CW : ZDT_MOTOR_DIR_CCW);
    }
}

static void ScanKeys(uint32_t now, bool idle)
{
    uint8_t raw = GPIO_ReadKeys();
    view.pressedKeys = raw;
    if (raw != keys.raw)
    {
        keys.raw = raw;
        keys.changedMs = now;
    }
    /* 松手、换键或叠按立即停，消抖只用于接受新的动作。 */
    if (view.moving && (!idle || raw != keys.gesture))
    {
        keys.locked = true;
        if (!StopJog()) Fault("停机发送失败");
        return;
    }
    if (!idle || (raw & (raw - 1u)) || (raw && keys.gesture && raw != keys.gesture))
        keys.locked = true;
    if (view.page == CAL_SERVO && view.servoPreview && (keys.locked || (raw & KEY_BACK)))
    {
        Servo_Hold();
        view.servoPreview = false;
        view.notice = "已停止";
    }
    if (now - keys.changedMs < BUTTON_DEBOUNCE_MS) return;
    if (keys.locked)
    {
        if (!raw && idle)
        {
            keys.locked = false;
            keys.gesture = 0;
        }
        return;
    }
    if (!raw)
    {
        if (keys.gesture && !keys.repeated) SingleTap(keys.gesture);
        keys.gesture = 0;
        return;
    }
    if (!keys.gesture)
    {
        keys.gesture = raw;
        keys.pressedMs = now;
        keys.repeated = false;
        ArmAxis *axis = KeyAxis(raw);
        /* 短按选轴，继续按住才点动。记录低点后，禁止换轴混用两组位置。 */
        if (axis && (view.page == CAL_SELECT ||
            ((view.page == CAL_LOW || view.page == CAL_REFERENCE || view.page == CAL_EXISTING)
             && axis != view.axis)))
        {
            if (IsJogPage()) ZDT_CancelRequest();
            SelectAxis(axis);
            keys.gesture = raw;
            keys.locked = false;
        }
    }
    Held(now);
}

/* 电机电源独立于主控。中途掉线或失能后不再信任已对齐的多圈位置。 */
static void CheckReference(ArmAxis *axis)
{
    uint8_t bit = 1u << axis->address;
    bool measuring = view.axis == axis && (view.page == CAL_LOW_MM || view.page == CAL_HIGH ||
                                           view.page == CAL_HIGH_MM || view.page == CAL_REVIEW);
    if (!(referenced & bit) && !measuring) return;
    ZDT_Feedback feedback = ZDT_GetFeedback(axis->address);
    if (feedback.online && (feedback.flags & ZDT_STATUS_ENABLED) &&
        !(feedback.flags & ZDT_STATUS_STALL_PROTECTION))
        return;
    axis->zeroMm = NAN;
    ArmEncoder_ClearReference(axis->address);
    referenced &= ~bit;
    if (measuring)
    {
        if (!feedback.online) MotorFault(0x3a, -1, "状态读取超时");
        else if (feedback.flags & ZDT_STATUS_STALL_PROTECTION) MotorFault(0x3a, feedback.flags, "堵转保护已触发");
        else MotorFault(0x3a, feedback.flags, "电机失能");
    }
}

void Calibration_Poll(bool idle, bool monitorBusy)
{
    uint32_t now = HAL_GetTick();
    CheckReference(&lift);
    CheckReference(&reach);
    ScanKeys(now, idle);
    if (idle && !monitorBusy && IsJogPage()) ServiceAxis(now);
}
