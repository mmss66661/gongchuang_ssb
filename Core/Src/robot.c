#include "robot.h"
#include "chassis.h"
#include "damiao.h"
#include "zdt_stepper.h"
#include "hwt101.h"
#include "protocol.h"
#include "robot_config.h"
#include "robot_devices.h"
#include "arm_calibration.h"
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
    Command type;
    uint32_t id;
    uint32_t startedMs;
    Transfer transfer;
    OperatorStage stage;
    bool committed;
} active;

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

static bool Stop(uint32_t mech, const char *reason)
{
    if (Calibration_Active())
        return Calibration_Abort();
    bool drive = !mech || mech == ROBOT_CHASSIS_ID;
    bool arm = !mech || mech == ROBOT_OPERATOR_ID;
    bool ok = true;
    /* 0 号广播会影响同一总线的升降和伸缩轴。分机构停机时保护另一机构的事务。 */
    if (drive && (!mech || active.type != CMD_ACTUATE) && Chassis_Stop() != HAL_OK) ok = false;
    if (arm && Operator_Stop() != HAL_OK) ok = false;

    if (active.type != CMD_UNKNOWN && (active.type == CMD_ACTUATE ? arm : drive))
    {
        if (active.type == CMD_ACTUATE && active.committed) ReconcileDeck();
        Fail(active.type, active.id, Stage(), ok ? reason : "stop_failed");
        active.type = CMD_UNKNOWN;
    }
    if (!ok) Send("mcu_error", NULL, false, "\"reason\":\"stop_failed\"");
    return ok;
}

static bool HostControlsMotion(void)
{
    return active.type != CMD_UNKNOWN || Operator_Holding();
}

static void LinkFault(const char *reason)
{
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

static void Dispatch(const Request *request)
{
    lastHostMs = HAL_GetTick();
    hostOnline = true;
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
            if (yaw != INT32_MIN)
                snprintf(plane, sizeof(plane), "{\"x\":%u,\"z\":%u,\"yaw_mdeg\":%ld}",
                         (unsigned)x, (unsigned)z, (long)yaw);
            snprintf(data, sizeof(data), "\"count\":%u,\"head\":%u,\"last_id\":%lu,\"last_slot\":%u,"
                     "\"arm_calibrated\":%s,\"look_confirmed\":%s,\"holding\":%s,"
                     "\"plane\":%s,\"plane_error\":\"%s\",\"reconcile\":%s",
                     (unsigned)deck.count, (unsigned)deck.head,
                     (unsigned long)deck.lastId, deck.lastSlot,
                     Operator_Calibrated() ? "true" : "false",
                     active.type == CMD_UNKNOWN && !Calibration_Active() && Operator_LookReady() ?
                         "true" : "false",
                     Operator_Holding() ? "true" : "false", plane, planeError ? planeError : "",
                     deck.reconcile ? "true" : "false");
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
            return;
        }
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
    if (active.type != CMD_UNKNOWN)
    {
        Fail(request->type, request->id, "dispatch", "busy");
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
        if (byte == 0 || lineLength == PROTOCOL_LINE_MAX) discardLine = true;
        if (!discardLine) line[lineLength++] = (char)byte;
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

static void PollAction(bool monitorBusy)
{
    if (Operator_Holding())
    {
        const char *fault = Operator_Service();
        if (fault) { LinkFault(fault); return; }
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
    Calibration_Init();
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
    HWT101_SetMotion(active.type != CMD_UNKNOWN || Calibration_View()->moving, HAL_GetTick());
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
    /* 心跳沉默只改变首页在线状态。动作自身的期限由 PollAction 检查。 */
    if (hostOnline && HAL_GetTick() - lastHostMs >= ROBOT_HOST_ONLINE_MS)
        hostOnline = false;
    if (HostControlsMotion() && (GPIO_ReadKeys() & (1u << 7)))
    {
        Stop(0, "key_stop");
        Calibration_Poll(false, true);
        return;
    }
    bool monitorBusy = ZDT_MonitorPoll((!HostControlsMotion() || Operator_WaitingForLook()) &&
                                      !Calibration_Active());
    Calibration_Poll(!HostControlsMotion(), monitorBusy);
    if (!Calibration_Active()) PollAction(monitorBusy);
    Servo_Poll();
    StatusDisplay_Poll(hostOnline, active.type, active.id, deck.count);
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
