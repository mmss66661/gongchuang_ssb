#include "robot.h"
#include "chassis.h"
#include "damiao.h"
#include "zdt_stepper.h"
#include "hwt101.h"
#include "protocol.h"
#include "robot_config.h"
#include "robot_devices.h"
#include "arm_calibration.h"
#include "arm_limit.h"
#include "arm_travel.h"
#include "arm_encoder.h"
#include "servo.h"
#include "robot_uart.h"
#include "gpio.h"
#include <stdio.h>
#include <string.h>

#define SLOT_COUNT 3u

static char line[PROTOCOL_LINE_MAX + 1u];
static unsigned lineLength;
static bool discardLine, txFault;
static bool hostOnline;
static uint32_t lastHostMs;
static bool displayPending;
static uint32_t displayId;

static struct
{
    StartMode mode;
    uint8_t selected, zone, stableKey;
    uint32_t releasedMs, stableMs;
    bool active, emergency, released, releaseTiming, fired;
} start;

static struct
{
    Command type;
    uint32_t id;
    uint32_t startedMs;
    Transfer transfer;
    OperatorStage stage;
    bool committed;
} active;

/* 单电机测试：只驱动指定地址的步进电机，用于换电机/机械排查。 */
#define MOTOR_TEST_TIMEOUT_MS   3000u
#define MOTOR_TEST_TOL_COUNTS   3072u
static struct
{
    bool active;
    uint32_t id;
    uint8_t addr, dir;
    uint16_t rpm;
    uint32_t pulses;
    uint32_t startedMs;
    uint8_t stage;
    int64_t startCounts;
} motorTest;
/* 0=未运行 1=成功 2=超时 3=stall 4=motor_timeout 5=motor_uart 6=stop 7=其他 */
volatile uint8_t motorTestLastResult = 0u;

/* X 轴两端硬限位标定（串口 calx）：低速探测到挡块后由上位机输入两端半径。 */
#define ROBOT_X_LIMIT_TIMEOUT_MS 30000u
/* 上电后等待总线初始化与驱动器在线，先升 Z 到 look 高度，再自动做一次 X 内端回零。 */
#define ROBOT_X_AUTO_HOME_DELAY_MS 1000u
#define ROBOT_Z_AUTO_TIMEOUT_MS 20000u
typedef enum
{
    AUTO_Z_OFF, AUTO_Z_DELAY, AUTO_Z_ENABLE, AUTO_Z_PAIR, AUTO_Z_RAISE,
    AUTO_Z_DONE, AUTO_Z_FAILED
} AutoZStage;
static AutoZStage zAutoStage = AUTO_Z_OFF;
static uint32_t zAutoStartedMs;
static struct
{
    bool active;
    bool autoHome;
    uint32_t id;
    uint32_t startedMs;
    uint8_t direction;
    bool innerValid, outerValid;
    int64_t innerCounts, outerCounts;
    uint16_t innerPhase, outerPhase;
    float innerMm, outerMm;
} xLimit;
static bool xAutoHomePending, xAutoHomeFailed;
static uint32_t xAutoHomeSinceMs;

static bool AutoSequenceActive(void)
{
    return zAutoStage == AUTO_Z_DELAY || zAutoStage == AUTO_Z_ENABLE ||
           zAutoStage == AUTO_Z_PAIR || zAutoStage == AUTO_Z_RAISE;
}

static void FailAutoStart(void)
{
    if (zAutoStage == AUTO_Z_RAISE) ZDT_Stepper_Stop(ROBOT_Z_ID);
    zAutoStage = AUTO_Z_FAILED;
    xAutoHomePending = false;
    xAutoHomeFailed = true;
}

/* 只记录已确认交接的物料。单机构 stop 不应清空已装车的物料。 */
static struct
{
    uint8_t head, count;
    uint16_t picked, placed;
    uint32_t lastId;
    unsigned lastSlot;
    bool hasLast, reconcile;
} deck;

static const char *Stage(void)
{
    static const char *const names[] = {
        "align_source", "lower_source", "grip", "lift_source",
        "align_dest", "lower_dest", "release", "retract", "move"
    };
    if (active.type != CMD_ACTUATE) return "drive";
    return active.transfer.look ? "look" : names[active.stage];
}

static void Send(const char *kind, const uint32_t *id, bool ok, const char *data)
{
    char frame[352];
    char idField[28] = "";
    if (id) snprintf(idField, sizeof(idField), ",\"id\":%lu", (unsigned long)*id);
    int n = snprintf(frame, sizeof(frame),
                     "{\"t\":\"event\",\"kind\":\"%s\"%s,\"ok\":%s,\"data\":{%s}}\n",
                     kind, idField, ok ? "true" : "false", data);
    if (n <= 0 || (unsigned)n >= sizeof(frame) || !RobotUart_Send(frame, (unsigned)n))
    {
        txFault = true;
    }
}

static void Fail(Command type, uint32_t id, const char *stage, const char *reason)
{
    char data[192];
    if (!reason || strlen(reason) > 48 || strpbrk(reason, "\"\\\n\r\t")) reason = "device_error";
    if (type == CMD_ACTUATE && active.type == type && active.id == id &&
        active.transfer.code < OP_MOVE && strcmp(stage, Stage()) == 0)
        snprintf(data, sizeof(data), "\"stage\":\"%s\",\"reason\":\"%s\",\"slot\":%u,"
                 "\"count\":%u,\"head\":%u,\"committed\":%s", stage, reason,
                 (unsigned)active.transfer.slot, (unsigned)deck.count, (unsigned)deck.head,
                 active.committed ? "true" : "false");
    else snprintf(data, sizeof(data), "\"stage\":\"%s\",\"reason\":\"%s\"", stage, reason);
    Send(Protocol_Event(type), &id, false, data);
}

static void ReconcileDeck(void)
{
    if (deck.reconcile) return;
    deck.reconcile = true;
    char data[144];
    snprintf(data, sizeof(data),
             "\"reason\":\"deck_reconcile\",\"last_id\":%lu,\"slot\":%u,"
             "\"count\":%u,\"head\":%u,\"committed\":true",
             (unsigned long)deck.lastId, deck.lastSlot, (unsigned)deck.count, (unsigned)deck.head);
    Send("mcu_error", NULL, false, data);
}

static void MotorTestFinish(bool ok, const char *reason)
{
    char data[96];
    if (ok)
    {
        snprintf(data, sizeof(data), "\"addr\":%u,\"pulses\":%lu",
                 (unsigned)motorTest.addr, (unsigned long)motorTest.pulses);
    }
    else
    {
        if (!reason || strlen(reason) > 48 || strpbrk(reason, "\"\\\n\r\t")) reason = "device_error";
        snprintf(data, sizeof(data), "\"addr\":%u,\"reason\":\"%s\"",
                 (unsigned)motorTest.addr, reason);
    }
    Send("motor_done", &motorTest.id, ok, data);
    uint8_t code = 7u;
    if (ok) code = 1u;
    else if (reason && !strcmp(reason, "timeout")) code = 2u;
    else if (reason && !strcmp(reason, "stall")) code = 3u;
    else if (reason && !strcmp(reason, "motor_timeout")) code = 4u;
    else if (reason && !strcmp(reason, "motor_uart")) code = 5u;
    else if (reason && !strcmp(reason, "stopped")) code = 6u;
    motorTestLastResult = code;
    motorTest.active = false;
    motorTest.stage = 0;
}

static HAL_StatusTypeDef MotorTestStep(const char **reason)
{
    uint8_t flags;
    int64_t counts;
    HAL_StatusTypeDef status;
    uint8_t address = motorTest.addr;
    switch (motorTest.stage)
    {
        case 0:
            status = ZDT_PollPosition(address, &motorTest.startCounts);
            if (status == HAL_OK) motorTest.stage = 1;
            break;
        case 1:
            status = ZDT_PollMoveRelative(address, motorTest.dir, motorTest.rpm,
                                          CHASSIS_ACCELERATION, motorTest.pulses);
            if (status == HAL_OK) motorTest.stage = 2;
            break;
        case 2:
            status = ZDT_PollFlags(address, &flags);
            if (status == HAL_OK)
            {
                if (flags & ZDT_STATUS_STALL_PROTECTION)
                {
                    *reason = "stall";
                    return HAL_ERROR;
                }
                motorTest.stage = 3;
            }
            break;
        case 3:
            status = ZDT_PollPosition(address, &counts);
            if (status == HAL_OK)
            {
                int64_t expected = (int64_t)motorTest.pulses * ZDT_POSITION_COUNTS_PER_REV /
                                   ZDT_PULSES_PER_REVOLUTION;
                int64_t travelled = counts - motorTest.startCounts;
                if (travelled < 0) travelled = -travelled;
                if (travelled >= expected - MOTOR_TEST_TOL_COUNTS &&
                    travelled <= expected + MOTOR_TEST_TOL_COUNTS)
                {
                    return HAL_OK;
                }
                motorTest.stage = 2;
            }
            break;
        default:
            *reason = "state";
            return HAL_ERROR;
    }
    if (status == HAL_BUSY || status == HAL_OK) return HAL_BUSY;
    *reason = status == HAL_TIMEOUT ? "motor_timeout" : "motor_uart";
    return status;
}

static bool Stop(uint32_t mech, const char *reason)
{
    if (Calibration_Active())
        return Calibration_Abort();
    bool drive = !mech || mech == ROBOT_CHASSIS_ID;
    bool arm = !mech || mech == ROBOT_OPERATOR_ID;
    bool ok = true;
    bool calx = xLimit.active;
    bool autoHome = calx && xLimit.autoHome;
    if (!mech || mech == ROBOT_OPERATOR_ID)
    {
        xAutoHomePending = false;
        if (AutoSequenceActive())
        {
            if (zAutoStage == AUTO_Z_RAISE && ZDT_Stepper_Stop(ROBOT_Z_ID) != HAL_OK)
                ok = false;
            zAutoStage = AUTO_Z_OFF;
        }
    }
    if (calx && arm) ArmLimit_Abort();
    /* 0 号广播会影响同一总线的升降和伸缩轴。分机构停机时保护另一机构的事务。 */
    if (drive && (!mech || active.type != CMD_ACTUATE) && Chassis_Stop() != HAL_OK) ok = false;
    if (arm && Operator_Stop() != HAL_OK) ok = false;

    if (motorTest.active && (!mech || mech == ROBOT_CHASSIS_ID))
    {
        MotorTestFinish(false, ok ? reason : "stop_failed");
    }

    if (calx && arm)
    {
        xLimit.active = false;
        xLimit.autoHome = false;
        if (!autoHome) Fail(CMD_CALX, xLimit.id, "calx", ok ? reason : "stop_failed");
    }

    if (active.type != CMD_UNKNOWN && (active.type == CMD_ACTUATE ? arm : drive))
    {
        if (active.type == CMD_ACTUATE && active.committed) ReconcileDeck();
        Fail(active.type, active.id, Stage(), ok ? reason : "stop_failed");
        active.type = CMD_UNKNOWN;
    }
    if (!ok) Send("mcu_error", NULL, false, "\"reason\":\"stop_failed\"");
    return ok;
}

static void StartReset(void)
{
    memset(&start, 0, sizeof(start));
}

void Robot_StartFeedback(uint8_t *mode, uint8_t *zone, uint8_t *selected)
{
    if (mode) *mode = !start.active ? 0u : start.emergency ? 3u : start.mode == START_SINGLE ? 2u : 1u;
    if (zone) *zone = start.zone;
    if (selected) *selected = start.selected;
}

static const char *StartReady(void)
{
    DmFeedback dm = DM_Read();
    if (Calibration_Active() || AutoSequenceActive() || xAutoHomePending ||
        xAutoHomeFailed || xLimit.active || active.type != CMD_UNKNOWN ||
        motorTest.active || Operator_Holding() || !dm.online || dm.busFault ||
        (GPIO_ReadKeys() & (1u << 7)))
        return "busy";
    if (!Operator_Calibrated()) return "not_calibrated";
    if (deck.reconcile) return "reconcile";
    if (deck.count) return "deck_not_empty";
    return NULL;
}

static void StartSend(const uint32_t *id, bool ok, const char *reason)
{
    char data[112];
    if (ok)
    {
        snprintf(data, sizeof(data), "\"zone\":%u,\"selected\":%u",
                 (unsigned)start.zone, (unsigned)start.selected);
        Send("start_done", id, true, data);
    }
    else
    {
        snprintf(data, sizeof(data), "\"stage\":\"start\",\"reason\":\"%s\"",
                 reason ? reason : "device_error");
        Send("start_done", id, false, data);
    }
}

static void HandleStart(const Request *request)
{
    if (start.active && start.emergency)
    {
        StartSend(&request->id, false, "key_stop");
        return;
    }
    if (request->startMode == START_POLL)
    {
        if (!start.active) StartSend(&request->id, false, "not_armed");
        else if (!start.zone)
        {
            const char *reason = StartReady();
            if (reason) StartSend(&request->id, false, reason);
            else StartSend(&request->id, true, NULL);
        }
        else StartSend(&request->id, true, NULL);
        return;
    }
    const char *reason = StartReady();
    if (reason)
    {
        StartSend(&request->id, false, reason);
        return;
    }
    StartReset();
    start.active = true;
    start.mode = request->startMode;
    start.selected = start.mode == START_SINGLE ? 1u : 0u;
    StartSend(&request->id, true, NULL);
}

static void StartKeys(uint32_t now)
{
    uint8_t raw = GPIO_ReadKeys();
    if (raw & (1u << 7))
    {
        if (!start.emergency)
        {
            start.emergency = true;
            Stop(0, "key_stop");
            Send("mcu_error", NULL, false, "\"reason\":\"key_stop\"");
        }
        return;
    }
    if (start.emergency || start.zone) return;
    if (StartReady())
    {
        start.stableKey = 0;
        start.released = false;
        start.releaseTiming = false;
        start.fired = true;
        return;
    }
    if (!raw)
    {
        start.stableKey = 0;
        start.fired = false;
        if (!start.releaseTiming)
        {
            start.releaseTiming = true;
            start.releasedMs = now;
        }
        else if (now - start.releasedMs >= BUTTON_DEBOUNCE_MS)
        {
            start.released = true;
            start.releaseTiming = false;
        }
        return;
    }
    bool wasReleased = start.released;
    start.releaseTiming = false;
    if (start.fired || !wasReleased || raw == 3u || (raw & ~3u))
    {
        start.released = false;
        return;
    }
    if (raw != start.stableKey)
    {
        if (start.stableKey)
        {
            start.released = false;
            start.fired = true;
            return;
        }
        start.stableKey = raw;
        start.stableMs = now;
        return;
    }
    if (now - start.stableMs < BUTTON_DEBOUNCE_MS) return;
    start.released = false;
    start.fired = true;
    if (start.mode == START_SINGLE)
    {
        if (raw == 1u) start.selected = start.selected == 1u ? 2u : 1u;
        else start.zone = start.selected;
    }
    else
    {
        if (raw == 1u) start.zone = 1u;
        else if (raw == 2u) start.zone = 2u;
    }
}

static bool HostControlsMotion(void)
{
    return active.type != CMD_UNKNOWN || Operator_Holding() || motorTest.active ||
           xLimit.active || zAutoStage == AUTO_Z_RAISE;
}

static void LinkFault(const char *reason)
{
    if (start.active)
    {
        Stop(0, reason);
        StartReset();
    }
    bool moving = HostControlsMotion();
    if (!hostOnline && !moving) return;
    if (moving) Stop(0, reason);
    hostOnline = false;
    char data[64];
    snprintf(data, sizeof(data), "\"reason\":\"%s\"", reason);
    Send("mcu_error", NULL, false, data);
}

static const char *PrepareTransfer(const Request *request)
{
    if (request->code >= OP_MOVE)
    {
        active.stage = MOVE_TOOL;
        active.transfer = (Transfer){
            .code=request->code, .x=request->x, .y=request->y, .baseZ=request->z,
            .look=request->code == OP_MOVE && request->x == 0 && request->y == 0 && request->z == 0.25f
        };
        return Operator_Prepare(&active.transfer);
    }
    bool load = request->code == OP_FETCH || request->code == OP_RETRIEVE;
    if (load && deck.count == SLOT_COUNT) return "deck_full";
    if (!load && deck.count == 0) return "deck_empty";
    active.transfer = (Transfer){
        .code = request->code,
        .x = request->x,
        .y = request->y,
        .baseZ = request->z,
        .slot = load ? (deck.head + deck.count) % SLOT_COUNT : deck.head,
        .loading = load
    };
    active.stage = ALIGN_SOURCE;
    return Operator_Prepare(&active.transfer);
}

static void CalxFail(uint32_t id, const char *reason)
{
    Fail(CMD_CALX, id, "calx", reason ? reason : "device_error");
}

static bool CalxRadiusValid(float mm, float *radius)
{
    if (!isfinite(mm) || mm <= GEO_TIP_SIDE_MM + 0.05f || mm > 2000.0f) return false;
    if (!isfinite(ArmMotorCoordinate(ROBOT_X_ID, mm))) return false;
    if (radius) *radius = mm;
    return true;
}

/* newlib-nano 未启用浮点 printf，JSON 小数用整数定点格式化。 */
static void CalxJsonFixed(char *out, size_t size, float value, unsigned decimals)
{
    char text[48];
    int length;
    if (!(value == value) || value > 1.0e9f || value < -1.0e9f)
    {
        snprintf(text, sizeof(text), "null");
    }
    else
    {
        if (decimals > 8u) decimals = 8u;
        unsigned long scale = 1u;
        for (unsigned i = 0; i < decimals; ++i) scale *= 10u;
        bool negative = value < 0.0f;
        double magnitude = negative ? -(double)value : (double)value;
        unsigned long long scaled = (unsigned long long)(magnitude * (double)scale + 0.5);
        unsigned long whole = (unsigned long)(scaled / scale);
        unsigned long frac = (unsigned long)(scaled % scale);
        char digits[16];
        int n = snprintf(digits, sizeof(digits), "%lu", frac);
        if (n < 0) n = 0;
        if (decimals == 0u)
        {
            snprintf(text, sizeof(text), "%s%lu", negative ? "-" : "", whole);
        }
        else
        {
            char fracText[16];
            unsigned pos = 0;
            for (unsigned i = (unsigned)n; i < decimals && pos + 1u < sizeof(fracText); ++i)
                fracText[pos++] = '0';
            for (int i = 0; i < n && pos + 1u < sizeof(fracText); ++i)
                fracText[pos++] = digits[i];
            fracText[pos] = '\0';
            snprintf(text, sizeof(text), "%s%lu.%s", negative ? "-" : "", whole, fracText);
        }
    }
    length = (int)strlen(text);
    if (size == 0u) return;
    size_t copy = (size_t)length < size ? (size_t)length : size - 1u;
    memcpy(out, text, copy);
    out[copy] = '\0';
}

static const char *XAutoHomeState(void)
{
    if (xLimit.active && xLimit.autoHome) return "active";
    if (xAutoHomePending) return "pending";
    if (xAutoHomeFailed) return "failed";
    if (Calibration_XLimitSaved() && ArmEncoder_HasReference(ROBOT_X_ID)) return "done";
    return "off";
}

static bool BeginXAutoHome(void)
{
    if (Operator_Holding() && Operator_Stop() != HAL_OK) return false;
    Operator_ResetLook();
    ZDT_CancelRequest();
    if (ArmLimit_Start(ZDT_MOTOR_DIR_CW)) return false;
    xLimit.id = 0;
    xLimit.startedMs = HAL_GetTick();
    xLimit.direction = ZDT_MOTOR_DIR_CW;
    xLimit.innerValid = xLimit.outerValid = false;
    xLimit.autoHome = true;
    xLimit.active = true;
    return true;
}

static HAL_StatusTypeDef PollAxisEnable(uint8_t address, bool enabled)
{
    uint32_t start = HAL_GetTick();
    HAL_StatusTypeDef status;
    while ((status = ZDT_PollEnableState(address, enabled)) == HAL_BUSY)
    {
        if (HAL_GetTick() - start > 200u) return HAL_TIMEOUT;
        HAL_Delay(1);
    }
    return status;
}

static HAL_StatusTypeDef PollAxisPosition(uint8_t address, int64_t *counts)
{
    uint32_t start = HAL_GetTick();
    HAL_StatusTypeDef status;
    while ((status = ZDT_PollPosition(address, counts)) == HAL_BUSY)
    {
        if (HAL_GetTick() - start > 200u) return HAL_TIMEOUT;
        HAL_Delay(1);
    }
    return status;
}

static HAL_StatusTypeDef PollAxisFlags(uint8_t address, uint8_t *flags)
{
    uint32_t start = HAL_GetTick();
    HAL_StatusTypeDef status;
    while ((status = ZDT_PollFlags(address, flags)) == HAL_BUSY)
    {
        if (HAL_GetTick() - start > 200u) return HAL_TIMEOUT;
        HAL_Delay(1);
    }
    return status;
}

static HAL_StatusTypeDef PollAxisEncoder(uint8_t address, uint16_t *phase)
{
    uint32_t start = HAL_GetTick();
    HAL_StatusTypeDef status;
    while ((status = ZDT_PollEncoder(address, phase)) == HAL_BUSY)
    {
        if (HAL_GetTick() - start > 200u) return HAL_TIMEOUT;
        HAL_Delay(1);
    }
    return status;
}

/* 示教时电机已失能，编码器基准会被清除；按最近有效标定或 CAD 基准从原始计数换算。 */
static bool PoseAxisMm(uint8_t id, int64_t counts, uint16_t phase, float *mm)
{
    ArmAxis axis;
    if (!mm) return false;
    if (Calibration_SavedAxis(id, &axis) && isfinite(axis.zeroMm) &&
        isfinite(axis.mmPerRev) && axis.mmPerRev != 0.0f)
    {
        float motorMm = Kin_AxisMm((KinScale){axis.mmPerRev, axis.zeroMm},
                                   counts, ZDT_POSITION_COUNTS_PER_REV);
        *mm = ArmMeasuredCoordinate(id, motorMm);
        return isfinite(*mm);
    }
    axis = id == ROBOT_X_ID ? reach : lift;
    int32_t position;
    if (!ArmCadPosition(id, (int32_t)phase, counts, &position) ||
        !ArmCadFit(&axis, position, counts)) return false;
    float motorMm = Kin_AxisMm((KinScale){axis.mmPerRev, axis.zeroMm},
                               counts, ZDT_POSITION_COUNTS_PER_REV);
    *mm = ArmMeasuredCoordinate(id, motorMm);
    return isfinite(*mm);
}

static void HandleCalx(const Request *request)
{
    const char *op = request->op ? request->op : "";
    uint32_t id = request->id;
    bool busy = xLimit.active || active.type != CMD_UNKNOWN || motorTest.active;
    if (!strcmp(op, "home_in"))
    {
        if (busy) { CalxFail(id, "busy"); return; }
        if (Operator_Holding() && Operator_Stop() != HAL_OK)
        {
            CalxFail(id, "stop_failed");
            return;
        }
        xAutoHomePending = false;
        xAutoHomeFailed = false;
        Operator_ResetLook();
        ZDT_CancelRequest();
        const char *error = ArmLimit_Start(ZDT_MOTOR_DIR_CW);
        if (error) { CalxFail(id, error); return; }
        xLimit.id = id;
        xLimit.startedMs = HAL_GetTick();
        xLimit.direction = ZDT_MOTOR_DIR_CW;
        xLimit.innerValid = xLimit.outerValid = false;
        xLimit.autoHome = false;
        xLimit.active = true;
        return;
    }
    if (!strcmp(op, "home_out"))
    {
        if (busy) { CalxFail(id, "busy"); return; }
        if (!xLimit.innerValid || !(xLimit.innerMm > GEO_TIP_SIDE_MM + 0.05f))
        {
            CalxFail(id, "inner_required");
            return;
        }
        if (Operator_Holding() && Operator_Stop() != HAL_OK)
        {
            CalxFail(id, "stop_failed");
            return;
        }
        xAutoHomePending = false;
        xAutoHomeFailed = false;
        Operator_ResetLook();
        ZDT_CancelRequest();
        const char *error = ArmLimit_Start(ZDT_MOTOR_DIR_CCW);
        if (error) { CalxFail(id, error); return; }
        xLimit.id = id;
        xLimit.startedMs = HAL_GetTick();
        xLimit.direction = ZDT_MOTOR_DIR_CCW;
        xLimit.outerValid = false;
        xLimit.autoHome = false;
        xLimit.active = true;
        return;
    }
    if (!strcmp(op, "set_in"))
    {
        if (busy) { CalxFail(id, "busy"); return; }
        if (!xLimit.innerValid) { CalxFail(id, "home_required"); return; }
        float radius;
        if (!request->hasMm || !CalxRadiusValid(request->mm, &radius))
        {
            CalxFail(id, "bad_mm");
            return;
        }
        xLimit.innerMm = radius;
        xLimit.outerValid = false;
        char mmBuf[24], data[160];
        CalxJsonFixed(mmBuf, sizeof(mmBuf), radius, 4u);
        snprintf(data, sizeof(data), "\"op\":\"set_in\",\"inner_mm\":%s,\"counts\":%ld,\"phase\":%u",
                 mmBuf, (long)xLimit.innerCounts, (unsigned)xLimit.innerPhase);
        Send("calx_done", &id, true, data);
        return;
    }
    if (!strcmp(op, "set_out"))
    {
        if (busy) { CalxFail(id, "busy"); return; }
        if (!xLimit.innerValid || !xLimit.outerValid ||
            !(xLimit.innerMm > GEO_TIP_SIDE_MM + 0.05f))
        {
            CalxFail(id, "points_required");
            return;
        }
        float rOut;
        if (!request->hasMm || !CalxRadiusValid(request->mm, &rOut))
        {
            CalxFail(id, "bad_mm");
            return;
        }
        float rIn = xLimit.innerMm;
        if (!(rOut > rIn + 1.0f))
        {
            CalxFail(id, "radius_order");
            return;
        }
        float sIn = ArmMotorCoordinate(ROBOT_X_ID, rIn);
        float sOut = ArmMotorCoordinate(ROBOT_X_ID, rOut);
        KinScale fit;
        if (!isfinite(sIn) || !isfinite(sOut) || !(sOut > sIn) ||
            !Kin_FitScale(xLimit.innerCounts, sIn, xLimit.outerCounts, sOut,
                          ZDT_POSITION_COUNTS_PER_REV, &fit) ||
            !isfinite(fit.mmPerRev) || !isfinite(fit.interceptMm) ||
            fit.mmPerRev * ArmTravelDirection(ROBOT_X_ID) <= 0.0f ||
            fabsf(fit.mmPerRev) < 20.0f || fabsf(fit.mmPerRev) > 500.0f)
        {
            CalxFail(id, "fit_failed");
            return;
        }
        ArmAxis axis = reach;
        axis.address = ROBOT_X_ID;
        axis.minMm = rIn;
        axis.maxMm = rOut;
        axis.mmPerRev = fit.mmPerRev;
        axis.zeroMm = fit.interceptMm;
        if (axis.rpm == 0u) axis.rpm = 60u;
        if (!Calibration_ApplyXLimit(&axis,
                                     xLimit.innerCounts, xLimit.innerPhase,
                                     xLimit.outerCounts, xLimit.outerPhase, true))
        {
            CalxFail(id, "save_failed");
            return;
        }
        xLimit.outerMm = rOut;
        char inBuf[24], outBuf[24], scaleBuf[24], zeroBuf[24], data[224];
        CalxJsonFixed(inBuf, sizeof(inBuf), rIn, 4u);
        CalxJsonFixed(outBuf, sizeof(outBuf), rOut, 4u);
        CalxJsonFixed(scaleBuf, sizeof(scaleBuf), fit.mmPerRev, 5u);
        CalxJsonFixed(zeroBuf, sizeof(zeroBuf), fit.interceptMm, 5u);
        snprintf(data, sizeof(data),
                 "\"op\":\"set_out\",\"min_mm\":%s,\"max_mm\":%s,"
                 "\"mm_per_rev\":%s,\"zero_mm\":%s",
                 inBuf, outBuf, scaleBuf, zeroBuf);
        Send("calx_done", &id, true, data);
        return;
    }
    if (!strcmp(op, "disable"))
    {
        /* 示教前释放机构：达妙失能，X/Z 步进失能，可用手推动。 */
        if (busy || AutoSequenceActive()) { CalxFail(id, "busy"); return; }
        if (Operator_Holding() && Operator_Stop() != HAL_OK)
        {
            CalxFail(id, "stop_failed");
            return;
        }
        bool dm = DM_Stop();
        HAL_StatusTypeDef sx = PollAxisEnable(ROBOT_X_ID, false);
        HAL_StatusTypeDef sz = PollAxisEnable(ROBOT_Z_ID, false);
        char data[96];
        snprintf(data, sizeof(data), "\"op\":\"disable\",\"dm\":%s,\"x\":%s,\"z\":%s",
                 dm ? "true" : "false", sx == HAL_OK ? "true" : "false",
                 sz == HAL_OK ? "true" : "false");
        Send("calx_done", &id, dm && sx == HAL_OK && sz == HAL_OK, data);
        return;
    }
    if (!strcmp(op, "pose"))
    {
        /* 读取当前示教姿态：X 半径、Z 夹持中心高度和达妙角度，换算云台系坐标。 */
        if (busy || AutoSequenceActive()) { CalxFail(id, "busy"); return; }
        int64_t xCounts = 0, zCounts = 0;
        float radius = NAN, height = NAN;
        uint8_t xFlags = 0, zFlags = 0;
        uint16_t xPhase = 0, zPhase = 0;
        bool okXC = PollAxisPosition(ROBOT_X_ID, &xCounts) == HAL_OK;
        bool okZC = PollAxisPosition(ROBOT_Z_ID, &zCounts) == HAL_OK;
        bool okXF = PollAxisFlags(ROBOT_X_ID, &xFlags) == HAL_OK;
        bool okZF = PollAxisFlags(ROBOT_Z_ID, &zFlags) == HAL_OK;
        bool okXP = PollAxisEncoder(ROBOT_X_ID, &xPhase) == HAL_OK;
        bool okZP = PollAxisEncoder(ROBOT_Z_ID, &zPhase) == HAL_OK;
        bool okX = okXC && okXP && PoseAxisMm(ROBOT_X_ID, xCounts, xPhase, &radius);
        bool okZ = okZC && okZP && PoseAxisMm(ROBOT_Z_ID, zCounts, zPhase, &height);
        DmFeedback dm = DM_Read();
        float feedback = dm.angleValid ? dm.positionRad * 57.29577951f : NAN;
        float body = isfinite(feedback)
                   ? (feedback - ARM_YAW_ZERO_DEG) / ARM_YAW_RATIO : NAN;
        float s = isfinite(radius) ? ArmMotorCoordinate(ROBOT_X_ID, radius) : NAN;
        float xMm = isfinite(s) && isfinite(body)
                  ? s * cosf(body * 0.01745329252f) - GEO_TIP_SIDE_MM * sinf(body * 0.01745329252f)
                  : NAN;
        float yMm = isfinite(s) && isfinite(body)
                  ? s * sinf(body * 0.01745329252f) + GEO_TIP_SIDE_MM * cosf(body * 0.01745329252f)
                  : NAN;
        char xb[16], yb[16], rb[16], hb[16], fb[16], bb[16], db[16];
        CalxJsonFixed(xb, sizeof(xb), xMm, 3u);
        CalxJsonFixed(yb, sizeof(yb), yMm, 3u);
        CalxJsonFixed(rb, sizeof(rb), radius, 3u);
        CalxJsonFixed(hb, sizeof(hb), height, 3u);
        CalxJsonFixed(fb, sizeof(fb), feedback, 3u);
        CalxJsonFixed(bb, sizeof(bb), body, 3u);
        CalxJsonFixed(db, sizeof(db), height - ARM_GRIP_OFFSET_MM, 3u);
        char data[300];
        snprintf(data, sizeof(data),
                 "\"op\":\"pose\",\"ox\":%s,\"oz\":%s,\"r\":%s,\"h\":%s,\"bz\":%s,"
                 "\"fb\":%s,\"bd\":%s,\"x\":%s,\"y\":%s,"
                 "\"xc\":%ld,\"zc\":%ld,\"xp\":%u,\"zp\":%u,"
                 "\"xf\":%u,\"zf\":%u,\"fx\":%s,\"fz\":%s",
                 okX ? "true" : "false", okZ ? "true" : "false", rb, hb, db, fb, bb,
                 xb, yb, (long)xCounts, (long)zCounts,
                 (unsigned)xPhase, (unsigned)zPhase, (unsigned)xFlags, (unsigned)zFlags,
                 okXF ? "true" : "false", okZF ? "true" : "false");
        Send("calx_done", &id, okX && okZ && dm.angleValid, data);
        return;
    }
    if (!strcmp(op, "status"))
    {
        if (xLimit.active) { CalxFail(id, "busy"); return; }
        char minBuf[24], maxBuf[24], scaleBuf[24], zeroBuf[24];
        CalxJsonFixed(minBuf, sizeof(minBuf), reach.minMm, 3u);
        CalxJsonFixed(maxBuf, sizeof(maxBuf), reach.maxMm, 3u);
        CalxJsonFixed(scaleBuf, sizeof(scaleBuf), reach.mmPerRev, 4u);
        CalxJsonFixed(zeroBuf, sizeof(zeroBuf), reach.zeroMm, 4u);
        char data[288];
        snprintf(data, sizeof(data),
                 "\"op\":\"status\",\"has_saved\":%s,\"aligned\":%s,"
                 "\"auto_home\":\"%s\",\"inner_ready\":%s,\"outer_ready\":%s,"
                 "\"min_mm\":%s,\"max_mm\":%s,\"mm_per_rev\":%s,\"zero_mm\":%s",
                 Calibration_XLimitSaved() ? "true" : "false",
                 ArmEncoder_HasReference(ROBOT_X_ID) && isfinite(reach.zeroMm) ? "true" : "false",
                 XAutoHomeState(),
                 xLimit.innerValid ? "true" : "false",
                 xLimit.outerValid ? "true" : "false",
                 minBuf, maxBuf, scaleBuf, zeroBuf);
        Send("calx_done", &id, true, data);
        return;
    }
    CalxFail(id, "bad_op");
}

static void Dispatch(const Request *request)
{
    lastHostMs = HAL_GetTick();
    hostOnline = true;
    if (start.active && start.emergency && request->type != CMD_STOP &&
        request->type != CMD_PING)
    {
        Fail(request->type, request->id, "start", "key_stop");
        return;
    }
    if (start.active && !start.zone &&
        (request->type == CMD_MOVE || request->type == CMD_TURN ||
         request->type == CMD_ACTUATE || request->type == CMD_MOTOR ||
         request->type == CMD_CALX || request->type == CMD_DECK))
    {
        Fail(request->type, request->id, "start", "start_armed");
        return;
    }
    const char *kind = Protocol_Event(request->type);
    switch (request->type)
    {
        case CMD_PING:
        {
            char data[288];
            uint16_t x, z;
            int32_t yaw = INT32_MIN;
            char plane[80] = "null";
            const char *planeError = Operator_PlaneFeedback(&x, &z, &yaw);
            DmFeedback dm = DM_Read();
            if (yaw != INT32_MIN)
                snprintf(plane, sizeof(plane), "{\"x\":%u,\"z\":%u,\"yaw_mdeg\":%ld}",
                         (unsigned)x, (unsigned)z, (long)yaw);
            snprintf(data, sizeof(data), "\"count\":%u,\"head\":%u,\"last_id\":%lu,\"last_slot\":%u,"
                     "\"arm_calibrated\":%s,\"look_confirmed\":%s,\"holding\":%s,"
                     "\"plane\":%s,\"plane_error\":\"%s\",\"reconcile\":%s,"
                     "\"dm_online\":%s,\"dm_state\":%u,\"dm_bus_fault\":%s",
                     (unsigned)deck.count, (unsigned)deck.head,
                     (unsigned long)deck.lastId, deck.lastSlot,
                     Operator_Calibrated() ? "true" : "false",
                     active.type == CMD_UNKNOWN && !Calibration_Active() && Operator_LookReady() ?
                         "true" : "false",
                     Operator_Holding() ? "true" : "false", plane, planeError ? planeError : "",
                     deck.reconcile ? "true" : "false",
                     dm.online ? "true" : "false", (unsigned)dm.state,
                     dm.busFault ? "true" : "false");
            Send(kind, &request->id, true, data);
            return;
        }
        case CMD_STOP:
        {
            bool idle = active.type == CMD_UNKNOWN;
            bool canConfirm = request->validDeckAck && idle && deck.reconcile && request->lastId == deck.lastId;
            if (idle && active.committed && request->mech == ROBOT_OPERATOR_ID && !request->hasId)
                ReconcileDeck();
            bool ok = Stop(request->mech, "stopped");
            if (!request->mech) Operator_ResetLook();
            if (idle && (!request->mech || request->mech == ROBOT_OPERATOR_ID))
                active.committed = false;
            if (ok && request->acknowledgeDeck)
            {
                if (!canConfirm)
                {
                    if (request->hasId) Fail(request->type, request->id, "stop", "deck_ack_mismatch");
                    return;
                }
                deck.reconcile = false;
            }
            if (request->hasId)
            {
                Send(kind, &request->id, ok, ok ? "" : "\"reason\":\"stop_failed\"");
            }
            if (!request->mech) StartReset();
            return;
        }
        case CMD_START:
            HandleStart(request);
            return;
        case CMD_DISPLAY:
            if (displayPending)
            {
                Fail(request->type, request->id, "display", "busy");
            }
            else if (Display_Write(request->text, deck.picked, deck.placed) != HAL_OK)
            {
                Fail(request->type, request->id, "display", "unsupported_text");
            }
            else
            {
                displayId = request->id;
                displayPending = true;
            }
            return;
        default:
            break;
    }

    if (GPIO_ReadKeys() & (1u << 7))
    {
        Fail(request->type, request->id, "dispatch", "key_stop");
        return;
    }
    if (Calibration_Active())
    {
        Fail(request->type, request->id, "dispatch", "calibration_active");
        return;
    }
    if (request->type == CMD_MOTOR)
    {
        if (GPIO_ReadKeys() & (1u << 7))
        {
            Fail(request->type, request->id, "dispatch", "key_stop");
            return;
        }
        if (Calibration_Active())
        {
            Fail(request->type, request->id, "dispatch", "calibration_active");
            return;
        }
        if (active.type != CMD_UNKNOWN || motorTest.active || AutoSequenceActive())
        {
            Fail(request->type, request->id, "dispatch", "busy");
            return;
        }
        motorTest.active = true;
        motorTest.id = request->id;
        motorTest.addr = (uint8_t)request->mech;
        motorTest.dir = (uint8_t)request->y;
        motorTest.rpm = (uint16_t)(request->speed + 0.5f);
        motorTest.pulses = (uint32_t)request->x;
        motorTest.startedMs = lastHostMs;
        motorTest.stage = 0;
        motorTest.startCounts = 0;
        return;
    }
    if (active.type != CMD_UNKNOWN || motorTest.active || xLimit.active ||
        AutoSequenceActive())
    {
        Fail(request->type, request->id, "dispatch", "busy");
        return;
    }
    if (request->type == CMD_DECK)
    {
        if (deck.reconcile)
        {
            Fail(request->type, request->id, "deck", "deck_reconcile");
            return;
        }
        uint32_t head = request->hasHead ? request->head : deck.head;
        uint32_t count = request->hasCount ? request->count : deck.count;
        if (head >= SLOT_COUNT)
        {
            Fail(request->type, request->id, "deck", "invalid_head");
            return;
        }
        if (count > SLOT_COUNT)
        {
            Fail(request->type, request->id, "deck", "invalid_count");
            return;
        }
        deck.head = (uint8_t)head;
        deck.count = (uint8_t)count;
        deck.hasLast = false;
        deck.reconcile = false;
        char data[48];
        snprintf(data, sizeof(data), "\"count\":%u,\"head\":%u",
                 (unsigned)deck.count, (unsigned)deck.head);
        Send(kind, &request->id, true, data);
        return;
    }
    if (request->type == CMD_ACTUATE && request->code < OP_MOVE)
    {
        if (deck.hasLast && request->id == deck.lastId) ReconcileDeck();
        if (deck.reconcile)
        {
            Fail(request->type, request->id, "prepare", "deck_reconcile");
            return;
        }
    }
    if (request->type == CMD_CALX)
    {
        HandleCalx(request);
        return;
    }

    active.committed = false;
    const char *reason;
    switch (request->type)
    {
        case CMD_MOVE:
            reason = Chassis_BeginMove(request->x, request->y);
            break;
        case CMD_TURN:
            reason = Chassis_BeginTurn(request->angle, request->speed);
            break;
        case CMD_ACTUATE:
            reason = PrepareTransfer(request);
            break;
        default:
            reason = "unknown_command";
            break;
    }
    if (reason)
    {
        Fail(request->type, request->id, "prepare", reason);
        return;
    }
    active.type = request->type;
    active.id = request->id;
    active.startedMs = lastHostMs;
}

static void HostByte(uint8_t byte)
{
    if (byte != '\n')
    {
        if (discardLine)
        {
            /* 噪声行里遇到 JSON 起点时重新同步，避免前导噪声把整行作废。 */
            if (byte == '{')
            {
                discardLine = false;
                lineLength = 1;
                line[0] = '{';
            }
            return;
        }
        if (byte == 0 || (lineLength == 0 && byte != '{' &&
            byte != ' ' && byte != '\t' && byte != '\r'))
        {
            discardLine = true;
            lineLength = 0;
            return;
        }
        if (lineLength == PROTOCOL_LINE_MAX)
        {
            discardLine = true;
            lineLength = 0;
            return;
        }
        line[lineLength++] = (char)byte;
        return;
    }
    if (!discardLine && lineLength)
    {
        Request request;
        line[lineLength] = '\0';
        if (Protocol_Parse(line, &request))
        {
            Dispatch(&request);
        }
        else if (request.hasId)
        {
            Fail(request.type, request.id, "parse", "invalid_request");
        }
    }
    lineLength = 0;
    discardLine = false;
}

static void PollTransfer(void)
{
    const char *reason = NULL;
    HAL_StatusTypeDef status = Operator_Step(&active.transfer, active.stage, &reason);
    if (status == HAL_BUSY) return;
    if (status != HAL_OK)
    {
        Stop(ROBOT_OPERATOR_ID, reason);
        return;
    }

    if (active.stage == MOVE_TOOL)
    {
        const char *stage = active.transfer.look ? "look" : "moved";
        if (active.transfer.code == OP_PLANE_ALIGN) stage = "plane_aligned";
        if (active.transfer.code == OP_PLANE_OPEN) stage = "gripper_open";
        if (active.transfer.code == OP_PLANE_CLOSE) stage = "gripper_close";
        char data[56];
        snprintf(data, sizeof(data), "\"stage\":\"%s\",\"holding\":%s", stage,
                 Operator_Holding() ? "true" : "false");
        Send("actuate_done", &active.id, true, data);
        active.type = CMD_UNKNOWN;
        return;
    }
    /* RELEASE 成功才更新 FIFO；即使之后收臂中断，也不重复消费槽位。 */
    if (active.stage == RELEASE)
    {
        if (active.transfer.loading)
        {
            ++deck.count;
            ++deck.picked;
        }
        else
        {
            deck.head = (deck.head + 1u) % SLOT_COUNT;
            --deck.count;
            ++deck.placed;
        }
        active.committed = true;
        deck.hasLast = true;
        deck.lastId = active.id;
        deck.lastSlot = active.transfer.slot;
        Display_SetCounts(deck.picked, deck.placed);
    }
    if (active.stage != RETRACT)
    {
        ++active.stage;
        return;
    }
    char data[112];
    snprintf(data, sizeof(data), "\"slot\":%u,\"stage\":\"%s\",\"count\":%u,\"head\":%u,\"committed\":true",
             (unsigned)active.transfer.slot, active.transfer.loading ? "loaded" : "placed",
             (unsigned)deck.count, (unsigned)deck.head);
    Send(Protocol_Event(active.type), &active.id, true, data);
    active.committed = false;
    active.type = CMD_UNKNOWN;
}

/* 上电自动阶段：Z 先建基准并升到 look 高度，完成后才允许 X 内端回零。 */
static void PollAutoStart(bool monitorBusy)
{
    if (!AutoSequenceActive()) return;
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - zAutoStartedMs) >= ROBOT_Z_AUTO_TIMEOUT_MS)
    {
        FailAutoStart();
        return;
    }
    switch (zAutoStage)
    {
        case AUTO_Z_DELAY:
            if ((uint32_t)(now - zAutoStartedMs) >= ROBOT_X_AUTO_HOME_DELAY_MS &&
                ZDT_GetFeedback(ROBOT_Z_ID).online)
                zAutoStage = AUTO_Z_ENABLE;
            break;
        case AUTO_Z_ENABLE:
        {
            if (monitorBusy) return;
            ZDT_Feedback fb = ZDT_GetFeedback(ROBOT_Z_ID);
            if (!fb.online) return;
            if (fb.flags & ZDT_STATUS_STALL_PROTECTION)
            {
                FailAutoStart();
                return;
            }
            if (fb.flags & ZDT_STATUS_ENABLED)
            {
                zAutoStage = AUTO_Z_PAIR;
                return;
            }
            HAL_StatusTypeDef status = ZDT_PollEnable(ROBOT_Z_ID);
            if (status == HAL_BUSY) return;
            if (status != HAL_OK)
            {
                FailAutoStart();
                return;
            }
            zAutoStage = AUTO_Z_PAIR;
            break;
        }
        case AUTO_Z_PAIR:
            if (ArmEncoder_HasReference(ROBOT_Z_ID) && isfinite(lift.zeroMm))
            {
                if (monitorBusy) return;
                const char *reason = NULL;
                if (Operator_AutoLookZ(true, &reason) != HAL_BUSY)
                {
                    FailAutoStart();
                    return;
                }
                zAutoStage = AUTO_Z_RAISE;
            }
            break;
        case AUTO_Z_RAISE:
        {
            if (monitorBusy) return;
            const char *reason = NULL;
            HAL_StatusTypeDef status = Operator_AutoLookZ(false, &reason);
            if (status == HAL_BUSY) return;
            if (status == HAL_OK)
            {
                zAutoStage = AUTO_Z_DONE;
                return;
            }
            FailAutoStart();
            break;
        }
        default:
            break;
    }
}

static void PollAction(bool monitorBusy)
{
    if (AutoSequenceActive())
    {
        PollAutoStart(monitorBusy);
        return;
    }
    if (xLimit.active)
    {
        if (HAL_GetTick() - xLimit.startedMs >= ROBOT_X_LIMIT_TIMEOUT_MS)
        {
            ArmLimit_Abort();
            bool autoHome = xLimit.autoHome;
            xLimit.active = false;
            xLimit.autoHome = false;
            if (autoHome) xAutoHomeFailed = true;
            else CalxFail(xLimit.id, "timeout");
            return;
        }
        if (monitorBusy) return;
        const char *reason = NULL;
        HAL_StatusTypeDef status = ArmLimit_Step(&reason);
        if (status == HAL_BUSY) return;
        bool autoHome = xLimit.autoHome;
        uint32_t id = xLimit.id;
        uint8_t direction = xLimit.direction;
        xLimit.active = false;
        xLimit.autoHome = false;
        if (status != HAL_OK)
        {
            if (autoHome) xAutoHomeFailed = true;
            else CalxFail(id, reason ? reason : "homing_failed");
            return;
        }
        int64_t counts = ArmLimit_Counts();
        uint16_t phase = ArmLimit_Phase();
        char data[224];
        if (direction == ZDT_MOTOR_DIR_CW)
        {
            xLimit.innerCounts = counts;
            xLimit.innerPhase = phase;
            xLimit.innerValid = true;
            xLimit.outerValid = false;
            bool aligned = false;
            if (Calibration_XLimitSaved() && Calibration_AlignSavedXLimit(counts, phase))
            {
                aligned = true;
                xLimit.innerMm = reach.minMm;
            }
            if (autoHome)
            {
                if (!aligned) xAutoHomeFailed = true;
            }
            else
            {
                snprintf(data, sizeof(data),
                         "\"op\":\"home_in\",\"counts\":%ld,\"phase\":%u,\"aligned\":%s,\"stalled\":%s",
                         (long)counts, (unsigned)phase, aligned ? "true" : "false",
                         ArmLimit_Stalled() ? "true" : "false");
                Send("calx_done", &id, true, data);
            }
        }
        else
        {
            xLimit.outerCounts = counts;
            xLimit.outerPhase = phase;
            xLimit.outerValid = true;
            snprintf(data, sizeof(data),
                     "\"op\":\"home_out\",\"counts\":%ld,\"phase\":%u,\"stalled\":%s",
                     (long)counts, (unsigned)phase,
                     ArmLimit_Stalled() ? "true" : "false");
            Send("calx_done", &id, true, data);
        }
        return;
    }
    if (Operator_Holding())
    {
        const char *fault = Operator_Service();
        if (fault) { LinkFault(fault); return; }
    }
    if (motorTest.active)
    {
        if (HAL_GetTick() - motorTest.startedMs >= MOTOR_TEST_TIMEOUT_MS)
        {
            MotorTestFinish(false, "timeout");
            return;
        }
        if (monitorBusy) return;
        const char *reason = NULL;
        HAL_StatusTypeDef status = MotorTestStep(&reason);
        if (status == HAL_BUSY) return;
        MotorTestFinish(status == HAL_OK, reason);
        return;
    }
    if (active.type == CMD_UNKNOWN) return;
    bool arm = active.type == CMD_ACTUATE;
    uint32_t timeout = arm ? ROBOT_OPERATOR_TIMEOUT_MS : ROBOT_DRIVE_TIMEOUT_MS;
    if (arm && active.stage == MOVE_TOOL) timeout = ROBOT_ARM_MOVE_TIMEOUT_MS;
    if (HAL_GetTick() - active.startedMs >= timeout)
    {
        Stop(arm ? ROBOT_OPERATOR_ID : ROBOT_CHASSIS_ID, "timeout");
        return;
    }
    if (arm)
    {
        const char *fault = Operator_Service();
        if (fault) Stop(ROBOT_OPERATOR_ID, fault);
        else if (!monitorBusy) PollTransfer();
        return;
    }
    if (monitorBusy) return;
    const char *reason = NULL;
    HAL_StatusTypeDef status = Chassis_Poll(&reason);
    if (status == HAL_BUSY) return;
    if (status == HAL_OK)
    {
        Send(Protocol_Event(active.type), &active.id, true, "");
        active.type = CMD_UNKNOWN;
    }
    else
    {
        Stop(ROBOT_CHASSIS_ID, reason);
    }
}

void Robot_Init(void)
{
    StartReset();
    Calibration_Init();
    xLimit.active = false;
    xLimit.autoHome = false;
    xLimit.innerValid = xLimit.outerValid = false;
    xAutoHomePending = Calibration_XLimitSaved() && !ArmEncoder_HasReference(ROBOT_X_ID);
    xAutoHomeFailed = false;
    xAutoHomeSinceMs = HAL_GetTick();
    zAutoStage = xAutoHomePending ? AUTO_Z_DELAY : AUTO_Z_OFF;
    zAutoStartedMs = xAutoHomeSinceMs;
    HWT101_Reset();
    RobotUart_Init();
    DM_Init();
    Display_Init();
}

void Robot_Poll(void)
{
    RobotUart_ServiceTx();
    if (txFault)
    {
        txFault = false;
        LinkFault("tx_overflow");
    }
    if (RobotUart_LostData(HOST_PORT))
    {
        /* 单字节串口噪声仅丢弃当前残帧，不因一次毛刺发致命错误终止全场。 */
        discardLine = true;
        lineLength = 0;
    }
    if (RobotUart_LostData(IMU_PORT))
    {
        HWT101_Reset();
    }

    DM_Poll();
    if (start.active && (GPIO_ReadKeys() & (1u << 7))) StartKeys(HAL_GetTick());
    HWT101_SetMotion(active.type != CMD_UNKNOWN || Calibration_View()->moving ||
                     xLimit.active || zAutoStage == AUTO_Z_RAISE, HAL_GetTick());
    /* 限制单轮工作量，连续输入时也能运行本地动作状态机。 */
    uint8_t byte;
    for (unsigned i = 0; i < 256 && RobotUart_Read(IMU_PORT, &byte); ++i)
    {
        HWT101_Feed(byte, HAL_GetTick());
    }
    for (unsigned i = 0; i < 256 && RobotUart_Read(HOST_PORT, &byte); ++i)
    {
        HostByte(byte);
    }
    /* 有 Flash X 限位标定时，上电自动先把 Z 升到 look 高度，再向 X 内端硬限位回零。
     * 按住 K8 跳过整个自动阶段；回零期间暂停 ZDT 后台轮询并拒绝普通动作（busy）。 */
    if (AutoSequenceActive() && (GPIO_ReadKeys() & (1u << 7)))
    {
        if (zAutoStage == AUTO_Z_RAISE) ZDT_Stepper_Stop(ROBOT_Z_ID);
        zAutoStage = AUTO_Z_OFF;
        xAutoHomePending = false;
    }
    if (xAutoHomePending)
    {
        if (GPIO_ReadKeys() & (1u << 7))
        {
            xAutoHomePending = false;
        }
        else if (zAutoStage == AUTO_Z_DONE &&
                 !Calibration_Active() && active.type == CMD_UNKNOWN &&
                 !motorTest.active && !xLimit.active && !Operator_Holding() &&
                 !ArmEncoder_HasReference(ROBOT_X_ID) &&
                 (uint32_t)(HAL_GetTick() - xAutoHomeSinceMs) >= ROBOT_X_AUTO_HOME_DELAY_MS &&
                 ZDT_GetFeedback(ROBOT_X_ID).online)
        {
            xAutoHomePending = false;
            if (!BeginXAutoHome()) xAutoHomeFailed = true;
        }
    }
    /* 按键任务断联时停止并清除会话，独立调试指令仍由 PollAction 检查期限。 */
    if (hostOnline && HAL_GetTick() - lastHostMs >= ROBOT_HOST_ONLINE_MS)
    {
        hostOnline = false;
        if (start.active)
        {
            Stop(0, "host_offline");
            StartReset();
        }
    }
    if (HostControlsMotion() && (GPIO_ReadKeys() & (1u << 7)))
    {
        Stop(0, "key_stop");
        Calibration_Poll(false, true);
        return;
    }
    bool idle = !HostControlsMotion() && !Calibration_Active();
    /* 限位探测独占步进总线：暂停后台 ZDT 轮询，避免抢总线或提前清堵转。 */
    bool monitorBusy = false;
    if (!xLimit.active)
        monitorBusy = ZDT_MonitorPoll((!HostControlsMotion() || Operator_WaitingForLook()) &&
                                      !Calibration_Active(), idle);
    Calibration_Poll(!HostControlsMotion() && !start.active, monitorBusy);
    if (start.active) StartKeys(HAL_GetTick());
    if (!Calibration_Active()) PollAction(monitorBusy);
    Servo_Poll();
    Command status = start.active && (!start.zone || start.emergency) ? CMD_START : active.type;
    StatusDisplay_Poll(hostOnline, status, active.id, deck.count);
    HAL_StatusTypeDef lcd = Display_Poll();
    if (displayPending && lcd != HAL_BUSY)
    {
        displayPending = false;
        if (lcd == HAL_OK)
        {
            Send(Protocol_Event(CMD_DISPLAY), &displayId, true, "");
        }
        else
        {
            Fail(CMD_DISPLAY, displayId, "display", "spi_transfer");
        }
    }
}
