#include "damiao.h"
#include "can.h"
#include "robot_config.h"
#include <math.h>
#include <string.h>

#define DM_REG_MODE 0x0au
#define DM_REG_PMAX 0x15u
#define DM_POS_VEL 2u
#define DM_CONTROL_ID (0x100u + ROBOT_DM_ID)
/* 失能帧可能因驱动器保护/总线掉线收不到 state=0 回包；
 * 有限等待后退出 stopping，恢复状态和寄存器轮询，避免永久假死。 */
#define DM_STOP_TIMEOUT_MS 500u

_Static_assert(ROBOT_DM_ID > 0 && ROBOT_DM_ID <= 15, "Feedback contains a 4-bit motor ID");
_Static_assert(ROBOT_DM_MASTER_ID <= 0x7ff, "Expected a standard CAN master ID");
_Static_assert(sizeof(float) == 4, "DM position/velocity requires float32");

static DmFeedback feedback;
static uint32_t feedbackMs, queryMs, controlMs, stoppingMs;
static uint16_t rawPosition;
static uint8_t queryIndex;
static bool started, driving, stopping;

void DM_Init(void)
{
    /* 单独接收本轴反馈 ID 的标准数据帧，主循环读取 FIFO0。 */
    CAN_FilterTypeDef filter = {0};
    filter.FilterBank = 0;
    filter.SlaveStartFilterBank = 14;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = ROBOT_DM_MASTER_ID << 5;
    filter.FilterMaskIdHigh = 0xffe0u;
    filter.FilterMaskIdLow = 6u;  /* IDE、RTR */
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation = ENABLE;
    started = HAL_CAN_ConfigFilter(&hcan1, &filter) == HAL_OK && HAL_CAN_Start(&hcan1) == HAL_OK;
}

static bool Send(uint16_t id, uint8_t *payload, uint8_t length)
{
    if (!started || HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0) return false;
    CAN_TxHeaderTypeDef header = {0};
    header.StdId = id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = length;
    uint32_t mailbox;
    return HAL_CAN_AddTxMessage(&hcan1, &header, payload, &mailbox) == HAL_OK;
}

static bool Special(uint8_t code)
{
    uint8_t data[8];
    memset(data, 0xff, sizeof(data));
    data[7] = code;
    return Send(DM_CONTROL_ID, data, sizeof(data));
}

static void Decode(const uint8_t data[8], uint32_t now)
{
    /* 0x7ff 读寄存器与实时状态共用 MST_ID，不能把寄存器回包当成失能。 */
    if (data[0] == ROBOT_DM_ID && data[1] == 0 && data[2] == 0x33)
    {
        if (data[3] == DM_REG_PMAX)
        {
            float pmax;
            memcpy(&pmax, data + 4, sizeof(pmax));
            feedback.maxRad = (pmax > 0 && isfinite(pmax)) ? pmax : 0;
        }
        if (data[3] == DM_REG_MODE)
        {
            uint32_t mode;
            memcpy(&mode, data + 4, sizeof(mode));
            feedback.positionMode = mode == DM_POS_VEL;
        }
        return;
    }
    if ((data[0] & 0x0fu) != ROBOT_DM_ID) return;
    uint8_t state = data[0] >> 4;
    if (state > 1 && state < 8) return;
    feedback.state = state;
    rawPosition = ((uint16_t)data[1] << 8) | data[2];
    feedback.mosC = data[6];
    feedback.rotorC = data[7];
    feedback.online = true;
    feedbackMs = now;
    ++feedback.sequence;
    if (stopping && state == 0) stopping = false;
}

DmFeedback DM_Read(void)
{
    DmFeedback sample = feedback;
    sample.busFault = !started || (hcan1.Instance->ESR & CAN_ESR_BOFF) != 0;
    sample.online = sample.online && !sample.busFault &&
                    HAL_GetTick() - feedbackMs < ROBOT_DM_STALE_MS;
    sample.angleValid = sample.online && sample.maxRad > 0;
    sample.positionRad = (2.0f * rawPosition / 65535.0f - 1.0f) * sample.maxRad;
    return sample;
}

void DM_Poll(void)
{
    if (!started) return;
    uint32_t now = HAL_GetTick();
    for (unsigned n = 0; n < 3 && HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0); ++n)
    {
        CAN_RxHeaderTypeDef rx;
        uint8_t data[8];
        if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rx, data) != HAL_OK) break;
        if (rx.StdId == ROBOT_DM_MASTER_ID && rx.IDE == CAN_ID_STD &&
            rx.RTR == CAN_RTR_DATA && rx.DLC == 8) Decode(data, now);
    }
    if (feedback.online && now - feedbackMs >= ROBOT_DM_STALE_MS)
    {
        feedback.online = false;
        feedback.maxRad = 0;
        feedback.positionMode = false;
    }
    if (stopping)
    {
        if (now - stoppingMs >= DM_STOP_TIMEOUT_MS)
        {
            stopping = false;
            queryMs = now;
            return;
        }
        if (now - queryMs >= 40u)
        {
            queryMs = now;
            Special(0xfd);
        }
        return;
    }
    /* 控制帧自带反馈。上电空闲时只读状态、PMAX 和控制模式，不写驱动器配置。 */
    if ((driving && now - controlMs < 30u) || now - queryMs < 40u) return;
    static const uint8_t registers[] = {0, DM_REG_PMAX, 0, DM_REG_MODE};
    uint8_t reg = registers[queryIndex];
    uint8_t data[8] = {ROBOT_DM_ID, 0, reg ? 0x33 : 0xcc, reg};
    if (Send(0x7ff, data, reg ? 8u : 4u))
    {
        queryIndex = (queryIndex + 1u) % sizeof(registers);
        queryMs = now;
    }
}

bool DM_Enable(void)
{
    DmFeedback current = DM_Read();
    if (stopping || !current.angleValid || !current.positionMode || current.state > 1) return false;
    if (current.state == 0 && !Special(0xfc)) return false;
    driving = true;
    controlMs = HAL_GetTick();
    return true;
}

bool DM_Position(float positionRad, float maxRadPerSec)
{
    DmFeedback current = DM_Read();
    if (!driving || !current.angleValid || !current.positionMode || current.state != 1 ||
        !isfinite(positionRad) || fabsf(positionRad) > current.maxRad ||
        !isfinite(maxRadPerSec) || maxRadPerSec <= 0) return false;
    /* 两款 STM32 均为小端，位置速度模式使用两个连续的 IEEE-754 float。 */
    uint8_t data[8];
    memcpy(data, &positionRad, sizeof(float));
    memcpy(data + 4, &maxRadPerSec, sizeof(float));
    if (!Send(DM_CONTROL_ID, data, sizeof(data))) return false;
    controlMs = HAL_GetTick();
    return true;
}

bool DM_Stop(void)
{
    if (!driving && !stopping && !(feedback.online && feedback.state == 1 && feedback.positionMode))
        return true;
    driving = false;
    stopping = true;
    stoppingMs = HAL_GetTick();
    queryMs = stoppingMs;
    HAL_CAN_AbortTxRequest(&hcan1, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    return Special(0xfd);
}
