#include "arm_limit.h"
#include "arm_config.h"
#include "arm_encoder.h"
#include "zdt_stepper.h"

/* 低速、小步探测硬限位：单步 96 脉冲（约 3.7 mm），18 rpm。
 * 到达挡块后位置不再推进即停，不依赖驱动器长时间堵转保护。 */
#define LIMIT_X_RPM              18u
#define LIMIT_X_STEP_PULSES      96u
#define LIMIT_X_STEP_COUNTS      ((int32_t)((uint64_t)LIMIT_X_STEP_PULSES * ZDT_POSITION_COUNTS_PER_REV / ZDT_PULSES_PER_REVOLUTION))
#define LIMIT_X_MIN_PROGRESS     (LIMIT_X_STEP_COUNTS / 4)
#define LIMIT_X_DONE_PROGRESS    (LIMIT_X_STEP_COUNTS * 3 / 4)
#define LIMIT_X_STEP_TIMEOUT_MS  800u
#define LIMIT_X_STEP_HARD_MS     1600u
#define LIMIT_X_STOP_WAIT_MS     100u
#define LIMIT_X_MAX_STEPS        80u
#define LIMIT_X_ENABLE_TRIES     3u
#define LIMIT_X_CLEAR_TRIES      3u

typedef enum
{
    LIM_IDLE, LIM_PREP, LIM_ENABLE, LIM_ENABLE_WAIT, LIM_CLEAR, LIM_CLEAR_WAIT,
    LIM_READ_START, LIM_SEND, LIM_WAIT_STEP, LIM_STOP_WAIT, LIM_FINAL_WAIT
} LimitStage;

typedef struct
{
    bool active;
    uint8_t direction;
    LimitStage stage;
    uint32_t stageMs;
    uint32_t stepMs;
    int64_t stepStartCounts;
    int64_t counts;
    uint16_t phase;
    uint16_t steps;
    uint8_t tries;
} LimitState;

static LimitState lim;

static HAL_StatusTypeDef LimitFail(const char **reason, const char *text)
{
    ZDT_Stepper_Stop(ROBOT_X_ID);
    lim.active = false;
    lim.stage = LIM_IDLE;
    if (reason) *reason = text;
    return HAL_ERROR;
}

bool ArmLimit_Active(void)
{
    return lim.active;
}

int64_t ArmLimit_Counts(void)
{
    return lim.counts;
}

uint16_t ArmLimit_Phase(void)
{
    return lim.phase;
}

const char *ArmLimit_Start(uint8_t direction)
{
    if (lim.active) return "busy";
    if (direction > ZDT_MOTOR_DIR_CCW) return "bad_direction";
    lim = (LimitState){0};
    lim.active = true;
    lim.direction = direction;
    lim.stage = LIM_PREP;
    lim.stageMs = HAL_GetTick();
    return NULL;
}

void ArmLimit_Abort(void)
{
    if (!lim.active) return;
    ZDT_Stepper_Stop(ROBOT_X_ID);
    lim.active = false;
    lim.stage = LIM_IDLE;
}

HAL_StatusTypeDef ArmLimit_Step(const char **reason)
{
    if (!lim.active) return LimitFail(reason, "not_active");
    uint32_t now = HAL_GetTick();
    uint8_t flags = 0;
    HAL_StatusTypeDef status;

    switch (lim.stage)
    {
        case LIM_PREP:
            status = ZDT_PollFlags(ROBOT_X_ID, &flags);
            if (status == HAL_BUSY) return HAL_BUSY;
            if (status != HAL_OK) return LimitFail(reason, "axis_feedback");
            if (flags & ZDT_STATUS_STALL_PROTECTION)
            {
                lim.tries = 0;
                lim.stage = LIM_CLEAR;
                return HAL_BUSY;
            }
            if (!(flags & ZDT_STATUS_ENABLED))
            {
                lim.tries = 0;
                lim.stage = LIM_ENABLE;
                return HAL_BUSY;
            }
            if (!(flags & ZDT_STATUS_AT_TARGET))
            {
                ZDT_Stepper_Stop(ROBOT_X_ID);
                return HAL_BUSY;
            }
            lim.stage = LIM_READ_START;
            return HAL_BUSY;

        case LIM_ENABLE:
            status = ZDT_PollEnable(ROBOT_X_ID);
            if (status == HAL_BUSY) return HAL_BUSY;
            if (status != HAL_OK && status != HAL_TIMEOUT)
                return LimitFail(reason, "axis_enable");
            if (++lim.tries > LIMIT_X_ENABLE_TRIES)
                return LimitFail(reason, "axis_enable");
            lim.stageMs = now;
            lim.stage = LIM_ENABLE_WAIT;
            return HAL_BUSY;

        case LIM_ENABLE_WAIT:
            if (now - lim.stageMs < 80u) return HAL_BUSY;
            lim.stage = LIM_PREP;
            return HAL_BUSY;

        case LIM_CLEAR:
            status = ZDT_PollClearStall(ROBOT_X_ID);
            if (status == HAL_BUSY) return HAL_BUSY;
            if (status != HAL_OK && status != HAL_TIMEOUT)
                return LimitFail(reason, "axis_clear_stall");
            if (++lim.tries > LIMIT_X_CLEAR_TRIES)
                return LimitFail(reason, "axis_stall");
            lim.stageMs = now;
            lim.stage = LIM_CLEAR_WAIT;
            return HAL_BUSY;

        case LIM_CLEAR_WAIT:
            if (now - lim.stageMs < 80u) return HAL_BUSY;
            lim.stage = LIM_PREP;
            return HAL_BUSY;

        case LIM_READ_START:
            status = ZDT_PollPosition(ROBOT_X_ID, &lim.stepStartCounts);
            if (status == HAL_BUSY) return HAL_BUSY;
            if (status != HAL_OK) return LimitFail(reason, "axis_feedback");
            lim.steps = 0;
            lim.stage = LIM_SEND;
            return HAL_BUSY;

        case LIM_SEND:
            status = ZDT_PollMoveRelative(ROBOT_X_ID, lim.direction, LIMIT_X_RPM,
                                          ARM_AXIS_ACCELERATION, LIMIT_X_STEP_PULSES);
            if (status == HAL_BUSY) return HAL_BUSY;
            if (status != HAL_OK && status != HAL_TIMEOUT)
                return LimitFail(reason, "axis_command");
            lim.stepMs = now;
            lim.stage = LIM_WAIT_STEP;
            return HAL_BUSY;

        case LIM_WAIT_STEP:
        {
            status = ZDT_PollFlags(ROBOT_X_ID, &flags);
            if (status == HAL_BUSY) return HAL_BUSY;
            if (status != HAL_OK) return LimitFail(reason, "axis_feedback");
            if (flags & ZDT_STATUS_STALL_PROTECTION)
                return LimitFail(reason, "axis_stall");
            if (!(flags & ZDT_STATUS_ENABLED))
                return LimitFail(reason, "axis_disabled");
            int64_t counts;
            status = ZDT_PollPosition(ROBOT_X_ID, &counts);
            if (status == HAL_BUSY) return HAL_BUSY;
            if (status != HAL_OK) return LimitFail(reason, "axis_feedback");
            int64_t moved = lim.direction == ZDT_MOTOR_DIR_CW
                          ? counts - lim.stepStartCounts
                          : lim.stepStartCounts - counts;
            if (moved < -LIMIT_X_MIN_PROGRESS)
                return LimitFail(reason, "axis_direction");
            if (moved >= LIMIT_X_DONE_PROGRESS ||
                ((flags & ZDT_STATUS_AT_TARGET) && moved >= LIMIT_X_STEP_COUNTS - 128))
            {
                lim.stepStartCounts = counts;
                if (++lim.steps >= LIMIT_X_MAX_STEPS)
                    return LimitFail(reason, "limit_not_found");
                lim.stage = LIM_SEND;
                return HAL_BUSY;
            }
            uint32_t elapsed = now - lim.stepMs;
            if (moved <= LIMIT_X_MIN_PROGRESS)
            {
                if (elapsed < LIMIT_X_STEP_TIMEOUT_MS) return HAL_BUSY;
                /* 位置不再推进：认为已到机械硬限位，立即停机并采最终位置。 */
                ZDT_Stepper_Stop(ROBOT_X_ID);
                lim.stageMs = now;
                lim.stage = LIM_STOP_WAIT;
                return HAL_BUSY;
            }
            if (elapsed < LIMIT_X_STEP_HARD_MS) return HAL_BUSY;
            return LimitFail(reason, "axis_stall");
        }

        case LIM_STOP_WAIT:
            if (now - lim.stageMs < LIMIT_X_STOP_WAIT_MS) return HAL_BUSY;
            lim.stage = LIM_FINAL_WAIT;
            lim.stageMs = now;
            return HAL_BUSY;

        case LIM_FINAL_WAIT:
        {
            status = ZDT_PollFlags(ROBOT_X_ID, &flags);
            if (status == HAL_BUSY) return HAL_BUSY;
            if (status != HAL_OK) return LimitFail(reason, "axis_feedback");
            if (flags & ZDT_STATUS_STALL_PROTECTION)
            {
                status = ZDT_PollClearStall(ROBOT_X_ID);
                if (status == HAL_BUSY) return HAL_BUSY;
                if (status != HAL_OK && status != HAL_TIMEOUT)
                    return LimitFail(reason, "axis_clear_stall");
                lim.stageMs = now;
                return HAL_BUSY;
            }
            int64_t counts;
            status = ZDT_PollPosition(ROBOT_X_ID, &counts);
            if (status == HAL_BUSY) return HAL_BUSY;
            if (status != HAL_OK) return LimitFail(reason, "axis_feedback");
            status = ArmEncoder_Poll(ROBOT_X_ID);
            if (status == HAL_BUSY) return HAL_BUSY;
            uint16_t phase;
            if (status != HAL_OK || !ArmEncoder_Get(ROBOT_X_ID, &phase))
            {
                if (now - lim.stageMs < 400u) return HAL_BUSY;
                return LimitFail(reason, "axis_encoder");
            }
            lim.counts = counts;
            lim.phase = phase;
            lim.active = false;
            lim.stage = LIM_IDLE;
            return HAL_OK;
        }

        default:
            return LimitFail(reason, "state");
    }
}
