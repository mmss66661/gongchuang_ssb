#include "zdt_stepper.h"
#include "arm_travel.h"
#include "arm_encoder.h"
#include "arm_calibration.h"
#include "usart.h"
#include <string.h>

#define ZDT_FRAME_GAP_MS 4u
#define ZDT_UART_TIMEOUT_MS 50u
#define ZDT_JOG_REPLY_MS 90u
#define ZDT_CHECKSUM 0x6Bu
#define ZDT_ACK_OK 0x02u
#define ZDT_ACK_REACHED 0x9Fu
#define ZDT_MONITOR_PERIOD_MS 30u
#define ZDT_MONITOR_TIMEOUT_MS 12u
#define ZDT_STALE_MS 800u

static ZDT_Feedback feedback[ZDT_MOTOR_COUNT];
static bool monitoring;

volatile uint32_t zdt_dbg_uart_init_status = 0;
volatile uint32_t zdt_dbg_enable_status = 0;
volatile uint32_t zdt_dbg_velocity_status = 0;
volatile uint32_t zdt_dbg_stop_status = 0;
volatile uint32_t zdt_dbg_relative_status = 0;
volatile uint32_t zdt_dbg_last_hal_status = 0;
volatile uint32_t zdt_dbg_last_command = 0;
volatile uint32_t zdt_dbg_last_command_ms = 0;
volatile uint32_t zdt_dbg_enable_cmd_count = 0;
volatile uint32_t zdt_dbg_velocity_cmd_count = 0;
volatile uint32_t zdt_dbg_stop_cmd_count = 0;
volatile uint32_t zdt_dbg_relative_cmd_count = 0;
volatile uint32_t zdt_dbg_uart_tx_count = 0;
volatile uint32_t zdt_dbg_uart_tx_error_count = 0;
volatile uint8_t zdt_dbg_last_frame[16] = {0};
volatile uint8_t zdt_dbg_last_frame_length = 0;
volatile uint8_t zdt_dbg_last_reply[8] = {0};
volatile uint32_t zdt_dbg_reply_status = HAL_OK;

static void zdt_dbg_record_command(uint32_t command,
                                   const uint8_t *frame,
                                   uint8_t length,
                                   uint32_t halStatus)
{
    zdt_dbg_last_command = command;
    zdt_dbg_last_command_ms = HAL_GetTick();
    zdt_dbg_last_hal_status = halStatus;
    zdt_dbg_last_frame_length = length;

    for (uint8_t index = 0; index < length; ++index)
    {
        zdt_dbg_last_frame[index] = frame[index];
    }
}

static HAL_StatusTypeDef WriteFrame(uint32_t command, uint8_t *frame, uint8_t length)
{
    /* 最长帧 13 字节，115200 下约 1.13 ms。只等本地发送，不在这里等驱动器。 */
    HAL_StatusTypeDef status = HAL_UART_Transmit(&huart4, frame, length, 4u);
    zdt_dbg_uart_tx_count++;
    if (status != HAL_OK)
    {
        zdt_dbg_uart_tx_error_count++;
    }
    zdt_dbg_record_command(command, frame, length, status);
    return status;
}

static HAL_StatusTypeDef ZDT_Transmit(uint32_t command, uint8_t *frame, uint8_t length)
{
    HAL_Delay(ZDT_FRAME_GAP_MS);
    __HAL_UART_CLEAR_OREFLAG(&huart4);
    return WriteFrame(command, frame, length);
}

static struct
{
    volatile bool pending;
    volatile bool rxError;
    volatile bool complete;
    bool retryRead;
    uint8_t byte, address, function, length, received;
    uint32_t lastMs;
    uint8_t reply[8];
} bus;

void ZDT_ReceiveError(void)
{
    bus.rxError = true;
}

/* 一条总线上可能穿插上一条 FD 的到位帧或 FE 的停机确认。
 * 按地址和功能码同步后才接收负载，整帧仍受原请求的超时限制。 */
void ZDT_ReceiveByte(void)
{
    if (!bus.pending || bus.complete) return;
    uint8_t byte = bus.byte;
    if (bus.received == 0)
    {
        if (byte == bus.address) bus.reply[bus.received++] = byte;
    }
    else if (bus.received == 1 && byte != bus.function)
    {
        bus.received = byte == bus.address ? 1u : 0u;
    }
    else
    {
        bus.reply[bus.received++] = byte;
        if (bus.received == bus.length)
        {
            bus.complete = true;
            return;
        }
    }
    if (HAL_UART_Receive_IT(&huart4, &bus.byte, 1u) != HAL_OK) bus.rxError = true;
}

static void AbortReceive(void)
{
    bus.pending = false;
    HAL_UART_AbortReceive(&huart4);
    bus.lastMs = HAL_GetTick();
}

static HAL_StatusTypeDef PollExchange(uint32_t command, uint8_t *frame, uint8_t length,
                                      uint8_t reply[8], uint8_t replyLength)
{
    uint32_t elapsed = HAL_GetTick() - bus.lastMs;
    if (!bus.pending)
    {
        if (elapsed < ZDT_FRAME_GAP_MS) return HAL_BUSY;
        __HAL_UART_CLEAR_OREFLAG(&huart4);
        bus.address = frame[0];
        bus.function = frame[1];
        bus.length = replyLength;
        bus.received = 0;
        bus.complete = false;
        bus.rxError = false;
        bus.pending = true;
        if (HAL_UART_Receive_IT(&huart4, &bus.byte, 1u) != HAL_OK)
        {
            AbortReceive();
            return HAL_ERROR;
        }
        HAL_StatusTypeDef status = WriteFrame(command, frame, length);
        bus.lastMs = HAL_GetTick();
        if (status != HAL_OK)
        {
            AbortReceive();
            return HAL_ERROR;
        }
        return HAL_BUSY;
    }
    uint32_t timeout = monitoring ? ZDT_MONITOR_TIMEOUT_MS : ZDT_UART_TIMEOUT_MS;
    /* 这里只等串口应答。点动即使没有及时回包，也会继续查询实际位置和状态。 */
    if (command == ZDT_DBG_CMD_RELATIVE && frame[10] == 2u && frame[11] == 0u)
        timeout = ZDT_JOG_REPLY_MS;
    if (!bus.rxError && !bus.complete && elapsed < timeout)
    {
        return HAL_BUSY;
    }

    bus.pending = false;
    bus.lastMs = HAL_GetTick();
    if (bus.rxError || !bus.complete)
    {
        HAL_UART_AbortReceive(&huart4);
        return bus.rxError ? HAL_ERROR : HAL_TIMEOUT;
    }
    memcpy(reply, bus.reply, replyLength);
    return HAL_OK;
}

static HAL_StatusTypeDef ZDT_Request(uint32_t command, uint8_t *frame, uint8_t length,
                                    uint8_t reply[8], uint8_t replyLength, bool poll)
{
    HAL_StatusTypeDef status;
    if (poll)
    {
        status = PollExchange(command, frame, length, reply, replyLength);
        if (status == HAL_BUSY) return HAL_BUSY;
    }
    else
    {
        status = ZDT_Transmit(command, frame, length);
        if (status == HAL_OK)
        {
            status = HAL_UART_Receive(&huart4, reply, replyLength, ZDT_UART_TIMEOUT_MS);
        }
    }
    bool read = command == ZDT_DBG_CMD_READ_FLAGS || command == ZDT_DBG_CMD_READ_POSITION ||
                command == ZDT_DBG_CMD_READ_ENCODER;
    if (status == HAL_OK)
    {
        bool valid = reply[0] == frame[0] && reply[1] == frame[1] &&
                     reply[replyLength - 1u] == ZDT_CHECKSUM;
        if (command == ZDT_DBG_CMD_READ_FLAGS) valid &= (reply[2] & 0x40u) == 0;
        if (command == ZDT_DBG_CMD_READ_POSITION) valid &= reply[2] <= 1u;
        if (!read)
        {
            /* 同步预装载必须等接收确认。独立位置指令也可能仅返回到位。 */
            bool immediate = command == ZDT_DBG_CMD_RELATIVE && frame[11] == 0;
            valid &= reply[2] == ZDT_ACK_OK || (immediate && reply[2] == ZDT_ACK_REACHED);
        }
        if (!valid) status = HAL_ERROR;
    }
    /* 只重试幂等查询。点动和使能不得因缺少确认而重复发送。 */
    if (poll && read && status != HAL_OK && !bus.retryRead)
    {
        bus.retryRead = true;
        return HAL_BUSY;
    }
    bus.retryRead = false;
    for (uint8_t index = 0; index < 8u; ++index)
    {
        zdt_dbg_last_reply[index] = reply[index];
    }
    zdt_dbg_reply_status = status;
    return status;
}

static HAL_StatusTypeDef Enable(uint8_t address, bool enabled, bool poll)
{
    uint8_t command[6] = {
        address,
        0xF3u,
        0xABu,
        enabled ? 1u : 0u,
        0u,
        ZDT_CHECKSUM
    };
    uint8_t reply[8] = {0};

    HAL_StatusTypeDef status = ZDT_Request(ZDT_DBG_CMD_ENABLE, command, sizeof(command),
                                           reply, 4u, poll);
    if (status == HAL_BUSY) return HAL_BUSY;
    zdt_dbg_enable_status = status;
    zdt_dbg_enable_cmd_count++;
    return status;
}

HAL_StatusTypeDef ZDT_Stepper_Enable(uint8_t address, bool enabled)
{
    return Enable(address, enabled, false);
}

HAL_StatusTypeDef ZDT_PollEnable(uint8_t address)
{
    return Enable(address, true, true);
}

HAL_StatusTypeDef ZDT_Stepper_SetVelocity(uint8_t address,
                                          uint8_t direction,
                                          uint16_t speedRpm,
                                          uint8_t acceleration)
{
    uint8_t command[8] = {
        address,
        0xF6u,
        direction,
        (uint8_t)(speedRpm >> 8),
        (uint8_t)speedRpm,
        acceleration,
        0u,
        ZDT_CHECKSUM
    };

    HAL_StatusTypeDef status = ZDT_Transmit(ZDT_DBG_CMD_VELOCITY, command, sizeof(command));
    zdt_dbg_velocity_status = status;
    zdt_dbg_velocity_cmd_count++;
    return status;
}

void ZDT_CancelRequest(void)
{
    if (bus.pending) AbortReceive();
    bus.retryRead = false;
    monitoring = false;
}

HAL_StatusTypeDef ZDT_Stepper_Stop(uint8_t address)
{
    uint8_t command[5] = {
        address,
        0xFEu,
        0x98u,
        0u,
        ZDT_CHECKSUM
    };

    ZDT_CancelRequest();
    /* 已满足帧间距时，急停直接发出。 */
    uint32_t elapsed = HAL_GetTick() - zdt_dbg_last_command_ms;
    if (elapsed < ZDT_FRAME_GAP_MS) HAL_Delay(ZDT_FRAME_GAP_MS - elapsed);
    __HAL_UART_CLEAR_OREFLAG(&huart4);
    HAL_StatusTypeDef status = WriteFrame(ZDT_DBG_CMD_STOP, command, sizeof(command));
    bus.lastMs = HAL_GetTick();
    zdt_dbg_stop_status = status;
    zdt_dbg_stop_cmd_count++;
    return status;
}

static HAL_StatusTypeDef SendPosition(uint8_t address, uint8_t direction,
                                      uint16_t speedRpm, uint8_t acceleration,
                                      uint32_t pulses, uint8_t mode,
                                      bool synchronized, bool poll)
{
    uint8_t command[13] = {
        address,
        0xFDu,
        direction,
        (uint8_t)(speedRpm >> 8),
        (uint8_t)speedRpm,
        acceleration,
        (uint8_t)(pulses >> 24),
        (uint8_t)(pulses >> 16),
        (uint8_t)(pulses >> 8),
        (uint8_t)pulses,
        mode,
        synchronized ? 1u : 0u,
        ZDT_CHECKSUM
    };
    uint8_t reply[8] = {0};

    HAL_StatusTypeDef status = ZDT_Request(ZDT_DBG_CMD_RELATIVE, command, sizeof(command),
                                           reply, 4u, poll);
    if (status == HAL_BUSY) return HAL_BUSY;
    zdt_dbg_relative_status = status;
    zdt_dbg_relative_cmd_count++;
    return status;
}

HAL_StatusTypeDef ZDT_Stepper_MoveRelative(uint8_t address, uint8_t direction,
                                          uint16_t speedRpm, uint8_t acceleration,
                                          uint32_t pulses)
{
    return SendPosition(address, direction, speedRpm, acceleration, pulses, 0u, false, false);
}

HAL_StatusTypeDef ZDT_Stepper_QueueRelative(uint8_t address, uint8_t direction,
                                           uint16_t speedRpm, uint8_t acceleration,
                                           uint32_t pulses, bool fromCurrentPosition)
{
    return SendPosition(address, direction, speedRpm, acceleration, pulses,
                        fromCurrentPosition ? 2u : 0u, true, false);
}

HAL_StatusTypeDef ZDT_PollQueue(uint8_t address, uint8_t direction, uint16_t rpm,
                                uint8_t acceleration, uint32_t pulses)
{
    return SendPosition(address, direction, rpm, acceleration, pulses, 2u, true, true);
}

HAL_StatusTypeDef ZDT_PollJog(uint8_t address, uint8_t direction, uint16_t pulses)
{
    /* Emm 02：相对实时位置，限量单步，立即执行。 */
    if (!ArmTravelDirection(address) || direction > ZDT_MOTOR_DIR_CCW ||
        pulses == 0 || pulses > ARM_JOG_FAST_PULSES) return HAL_ERROR;
    return SendPosition(address, direction, ArmJogRpm(address, pulses), 0u, pulses, 2u, false, true);
}

HAL_StatusTypeDef ZDT_PollAbsolute(uint8_t address, int32_t pulses, uint16_t rpm,
                                   uint8_t acceleration)
{
    uint8_t direction = pulses < 0 ? ZDT_MOTOR_DIR_CCW : ZDT_MOTOR_DIR_CW;
    uint32_t magnitude = pulses < 0 ? -(int64_t)pulses : pulses;
    uint8_t command[13] = {
        address,
        0xFDu,
        direction,
        (uint8_t)(rpm >> 8),
        (uint8_t)rpm,
        acceleration,
        (uint8_t)(magnitude >> 24),
        (uint8_t)(magnitude >> 16),
        (uint8_t)(magnitude >> 8),
        (uint8_t)magnitude,
        1u,
        0u,
        ZDT_CHECKSUM
    };
    /* 机械臂单轴独立启动，禁止留在底盘广播同步队列。
     * 驱动器对独立位置指令只在到位后回 0x9F，不能在发令时阻塞等应答；
     * 发出后由状态标志和实际位置核对到位。 */
    if (bus.pending || bus.retryRead) return HAL_BUSY;
    if (HAL_GetTick() - bus.lastMs < ZDT_FRAME_GAP_MS) return HAL_BUSY;
    __HAL_UART_CLEAR_OREFLAG(&huart4);
    HAL_StatusTypeDef status = WriteFrame(ZDT_DBG_CMD_RELATIVE, command, sizeof(command));
    bus.lastMs = HAL_GetTick();
    zdt_dbg_relative_status = status;
    zdt_dbg_relative_cmd_count++;
    return status;
}

HAL_StatusTypeDef ZDT_PollSync(void)
{
    if (HAL_GetTick() - bus.lastMs < ZDT_FRAME_GAP_MS) return HAL_BUSY;
    uint8_t frame[] = {0u, 0xFFu, 0x66u, ZDT_CHECKSUM};
    __HAL_UART_CLEAR_OREFLAG(&huart4);
    HAL_StatusTypeDef status = WriteFrame(ZDT_DBG_CMD_SYNC, frame, sizeof(frame));
    bus.lastMs = HAL_GetTick();
    return status;
}

HAL_StatusTypeDef ZDT_Stepper_StartSynchronized(void)
{
    uint8_t frame[] = {0u, 0xFFu, 0x66u, ZDT_CHECKSUM};
    return ZDT_Transmit(ZDT_DBG_CMD_SYNC, frame, sizeof(frame));
}

static HAL_StatusTypeDef ReadFlags(uint8_t address, uint8_t *flags, bool poll)
{
    uint8_t frame[] = {address, 0x3Au, ZDT_CHECKSUM};
    uint8_t reply[8] = {0};
    HAL_StatusTypeDef status = ZDT_Request(ZDT_DBG_CMD_READ_FLAGS, frame, sizeof(frame),
                                           reply, 4u, poll);
    if (status != HAL_BUSY && address >= 1 && address <= ZDT_MOTOR_COUNT)
    {
        ZDT_Feedback *motor = &feedback[address - 1u];
        motor->queried = true;
        motor->online = status == HAL_OK;
        motor->updatedMs = HAL_GetTick();
        motor->flags = motor->online ? reply[2] : 0;
    }
    if (status == HAL_OK)
    {
        *flags = reply[2];
    }
    return status;
}

HAL_StatusTypeDef ZDT_Stepper_ReadFlags(uint8_t address, uint8_t *flags)
{
    return ReadFlags(address, flags, false);
}

HAL_StatusTypeDef ZDT_PollFlags(uint8_t address, uint8_t *flags)
{
    return ReadFlags(address, flags, true);
}

ZDT_Feedback ZDT_GetFeedback(uint8_t address)
{
    if (!address || address > ZDT_MOTOR_COUNT) return (ZDT_Feedback){0};
    ZDT_Feedback motor = feedback[address - 1u];
    if (HAL_GetTick() - motor.updatedMs >= ZDT_STALE_MS) motor.online = false;
    if (!motor.online) motor.flags = 0;
    return motor;
}

bool ZDT_MonitorPoll(bool allowCadReference)
{
    static uint32_t lastMs;
    enum { FLAGS, ENCODER, CAD_REFERENCE };
    /* 31 即使在失能时也允许读取。自动配对只在空闲且驱动器报告停稳时进行。 */
    static const struct { uint8_t id, command; } cycle[] = {
        {1, FLAGS}, {2, FLAGS}, {ROBOT_X_ID, FLAGS}, {ROBOT_X_ID, ENCODER}, {ROBOT_X_ID, CAD_REFERENCE},
        {3, FLAGS}, {4, FLAGS}, {ROBOT_Z_ID, FLAGS}, {ROBOT_Z_ID, ENCODER}, {ROBOT_Z_ID, CAD_REFERENCE}
    };
    static unsigned slot;
    const unsigned slots = sizeof(cycle) / sizeof(cycle[0]);
    uint32_t now = HAL_GetTick();
    /* 上电先解除一次驱动器锁存的堵转保护：断电后 Z 可能停在机械底限位，
     * 保护标志会阻止自动配对和后续动作。只在上电后执行一次。 */
    static uint8_t clearAxis = ROBOT_X_ID;
    if (clearAxis)
    {
        if (bus.pending || bus.retryRead || now - lastMs < ZDT_MONITOR_PERIOD_MS ||
            now - bus.lastMs < ZDT_FRAME_GAP_MS) return false;
        uint8_t clear[4] = {clearAxis, 0x0Eu, 0x52u, ZDT_CHECKSUM};
        __HAL_UART_CLEAR_OREFLAG(&huart4);
        WriteFrame(ZDT_DBG_CMD_CLEAR_STALL, clear, sizeof(clear));
        bus.lastMs = HAL_GetTick();
        lastMs = bus.lastMs;
        clearAxis = clearAxis == ROBOT_X_ID ? ROBOT_Z_ID : 0u;
        return false;
    }
    bool start = !monitoring;
    if (start)
    {
        /* 不接管业务发出的在途查询，避免把位置应答当作状态。 */
        if (bus.pending || bus.retryRead || now - lastMs < ZDT_MONITOR_PERIOD_MS ||
            now - bus.lastMs < ZDT_FRAME_GAP_MS) return false;
        if (cycle[slot].command == CAD_REFERENCE &&
            (!allowCadReference || !Calibration_CadPending(cycle[slot].id)))
        {
            slot = (slot + 1u) % slots;
            return false;
        }
        monitoring = true;
        lastMs = now;
    }
    uint8_t flags;
    uint8_t id = cycle[slot].id;
    HAL_StatusTypeDef status;
    switch (cycle[slot].command)
    {
        case CAD_REFERENCE: status = Calibration_PollCadReference(id, start); break;
        case ENCODER: status = ArmEncoder_Poll(id); break;
        default: status = ZDT_PollFlags(id, &flags); break;
    }
    if (status == HAL_BUSY) return true;
    monitoring = false;
    slot = (slot + 1u) % slots;
    return false;
}

/* Emm 目标位置 33 和实时位置 36 的格式一致，均为带独立符号的多圈计数。 */
static HAL_StatusTypeDef ReadPosition(uint8_t address, uint8_t function, int64_t *counts, bool poll)
{
    uint8_t frame[] = {address, function, ZDT_CHECKSUM};
    uint8_t reply[8] = {0};
    HAL_StatusTypeDef status = ZDT_Request(ZDT_DBG_CMD_READ_POSITION, frame, sizeof(frame),
                                           reply, 8u, poll);
    if (status != HAL_OK)
    {
        return status;
    }
    uint32_t magnitude = ((uint32_t)reply[3] << 24) | ((uint32_t)reply[4] << 16) |
                         ((uint32_t)reply[5] << 8) | reply[6];
    *counts = reply[2] == 0u ? (int64_t)magnitude : -(int64_t)magnitude;
    return HAL_OK;
}

HAL_StatusTypeDef ZDT_Stepper_ReadPosition(uint8_t address, int64_t *counts)
{
    return ReadPosition(address, 0x36u, counts, false);
}

HAL_StatusTypeDef ZDT_PollPosition(uint8_t address, int64_t *counts)
{
    return ReadPosition(address, 0x36u, counts, true);
}

/* Emm42 V5 线性化单圈值。31 是无符号大端两字节，不能按 36 的带符号格式解析。 */
HAL_StatusTypeDef ZDT_PollEncoder(uint8_t address, uint16_t *phase)
{
    uint8_t frame[] = {address, 0x31u, ZDT_CHECKSUM};
    uint8_t reply[8] = {0};
    HAL_StatusTypeDef status = ZDT_Request(ZDT_DBG_CMD_READ_ENCODER, frame, sizeof(frame),
                                           reply, 5u, true);
    if (status == HAL_OK) *phase = ((uint16_t)reply[2] << 8) | reply[3];
    return status;
}

HAL_StatusTypeDef ZDT_PollTarget(uint8_t address, int64_t *counts)
{
    return ReadPosition(address, 0x33u, counts, true);
}
