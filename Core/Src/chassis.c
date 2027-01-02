#include "chassis.h"
#include "zdt_stepper.h"
#include "hwt101.h"
#include "robot_config.h"
#include <math.h>
#include <stddef.h>

#define CHASSIS_DRIVER_READY_MS     500u
#define CHASSIS_START_MS            2000u
#define CHASSIS_PROBE_INTERVAL_MS   100u
#define CHASSIS_POLL_INTERVAL_MS    20u
/* 短距离对位和转向约 1.87 mm。平移时行程至少一圈的轮子允许约 5.60 mm，
 * 超出精定位窗口时还要核对静止抖动，不能仅因经过目标附近就回包。 */
#define CHASSIS_TRAVEL_TOL_COUNTS   512
#define CHASSIS_CRUISE_TOL_COUNTS   1536
#define CHASSIS_STILL_COUNTS        32
/* 四轮都进容差后再等一小段，确认轮子已停稳才回报完成；否则上位机紧接着
 * 下发的相对指令会在轮子仍在收尾时读起点，导致本段行程对不上而超时。 */
#define CHASSIS_SETTLE_MS           300u
#define ALL_WHEELS                  ((1u << WHEEL_COUNT) - 1u)

typedef struct
{
    uint8_t address;
    uint8_t forwardDirection;
} WheelConfig;

static const WheelConfig wheels[WHEEL_COUNT] = {
    [LEFT_REAR]   = {1u, ZDT_MOTOR_DIR_CW},
    [RIGHT_REAR]  = {2u, ZDT_MOTOR_DIR_CCW},
    [LEFT_FRONT]  = {3u, ZDT_MOTOR_DIR_CW},
    [RIGHT_FRONT] = {4u, ZDT_MOTOR_DIR_CCW}
};

typedef struct
{
    ChassisStage stage;
    int32_t forwardPulses;
    int32_t leftPulses;
} ChassisLeg;

static const ChassisLeg route[] = {
    {CHASSIS_STAGE_FORWARD, (int32_t)CHASSIS_FORWARD_PULSES, 0},
    {CHASSIS_STAGE_LEFT,    0, (int32_t)CHASSIS_STRAFE_PULSES},
    {CHASSIS_STAGE_RIGHT,   0, -(int32_t)CHASSIS_STRAFE_PULSES},
    {CHASSIS_STAGE_REVERSE, -(int32_t)CHASSIS_FORWARD_PULSES, 0}
};

volatile ChassisStage chassis_dbg_stage = CHASSIS_STAGE_WAIT;
volatile HAL_StatusTypeDef chassis_dbg_status = HAL_OK;
volatile uint8_t chassis_dbg_motor_id = 0u;
volatile uint8_t chassis_dbg_motor_flags[WHEEL_COUNT] = {0};
volatile uint8_t chassis_dbg_online_mask = 0u;
volatile int32_t chassis_dbg_travel[WHEEL_COUNT] = {0};
volatile HAL_StatusTypeDef chassis_dbg_probe_status[WHEEL_COUNT] = {
    HAL_TIMEOUT, HAL_TIMEOUT, HAL_TIMEOUT, HAL_TIMEOUT
};

static void Chassis_WaitUntil(uint32_t bootMs, uint32_t atMs)
{
    uint32_t elapsedMs = HAL_GetTick() - bootMs;
    if (elapsedMs < atMs)
    {
        HAL_Delay(atMs - elapsedMs);
    }
}

static HAL_StatusTypeDef Chassis_CheckLinks(uint32_t bootMs)
{
    const uint8_t allOnline = (1u << WHEEL_COUNT) - 1u;
    chassis_dbg_stage = CHASSIS_STAGE_CHECK_LINK;

    do
    {
        for (Wheel wheel = LEFT_REAR; wheel < WHEEL_COUNT; ++wheel)
        {
            uint8_t bit = (uint8_t)(1u << wheel);
            if ((chassis_dbg_online_mask & bit) != 0u)
            {
                continue;
            }

            uint8_t flags;
            HAL_StatusTypeDef status = ZDT_Stepper_ReadFlags(wheels[wheel].address, &flags);
            chassis_dbg_probe_status[wheel] = status;
            if (status == HAL_OK)
            {
                chassis_dbg_motor_flags[wheel] = flags;
                chassis_dbg_online_mask |= bit;
            }
        }

        if (chassis_dbg_online_mask == allOnline)
        {
            return HAL_OK;
        }
        HAL_Delay(CHASSIS_PROBE_INTERVAL_MS);
    } while ((HAL_GetTick() - bootMs) < CHASSIS_START_MS);

    for (Wheel wheel = LEFT_REAR; wheel < WHEEL_COUNT; ++wheel)
    {
        if (chassis_dbg_probe_status[wheel] != HAL_OK)
        {
            chassis_dbg_motor_id = wheels[wheel].address;
            return chassis_dbg_probe_status[wheel];
        }
    }

    return HAL_TIMEOUT;
}

static bool TravelMatches(int64_t delta, uint32_t pulses)
{
    int64_t travelled = delta < 0 ? -delta : delta;
    int64_t expected = (int64_t)pulses * ZDT_POSITION_COUNTS_PER_REV / ZDT_PULSES_PER_REVOLUTION;
    return travelled >= expected - CHASSIS_TRAVEL_TOL_COUNTS &&
           travelled <= expected + CHASSIS_TRAVEL_TOL_COUNTS;
}

static HAL_StatusTypeDef Chassis_WaitForWheels(const int64_t startCounts[WHEEL_COUNT],
                                             const uint32_t pulses[WHEEL_COUNT])
{
    for (;;)
    {
        bool allReached = true;
        uint8_t pendingAddress = 0u;
        for (Wheel wheel = LEFT_REAR; wheel < WHEEL_COUNT; ++wheel)
        {
            uint8_t flags;
            uint8_t address = wheels[wheel].address;
            chassis_dbg_motor_id = address;
            HAL_StatusTypeDef status = ZDT_Stepper_ReadFlags(address, &flags);
            if (status != HAL_OK)
            {
                return status;
            }
            chassis_dbg_motor_flags[wheel] = flags;
            if ((flags & ZDT_STATUS_ENABLED) == 0u ||
                (flags & ZDT_STATUS_STALL_PROTECTION) != 0u)
            {
                return HAL_ERROR;
            }

            if ((flags & ZDT_STATUS_AT_TARGET) != 0u)
            {
                int64_t currentCounts;
                status = ZDT_Stepper_ReadPosition(address, &currentCounts);
                if (status != HAL_OK)
                {
                    return status;
                }
                if (TravelMatches(currentCounts - startCounts[wheel], pulses[wheel]))
                {
                    continue;
                }
            }

            allReached = false;
            pendingAddress = address;
        }

        if (allReached)
        {
            chassis_dbg_motor_id = 0u;
            return HAL_OK;
        }
        chassis_dbg_motor_id = pendingAddress;
        HAL_Delay(CHASSIS_POLL_INTERVAL_MS);
    }
}

static HAL_StatusTypeDef Chassis_RunLeg(const ChassisLeg *leg, uint32_t bootMs)
{
    int64_t startCounts[WHEEL_COUNT];
    uint32_t pulses[WHEEL_COUNT];
    bool firstLeg = leg->stage == CHASSIS_STAGE_FORWARD;
    /* 演示的输入是脉冲量，平移混合矩阵同样适用。 */
    float mixed[WHEEL_COUNT];
    if (!Kin_WheelTravel((BodyMotion){leg->forwardPulses, leg->leftPulses, 0}, mixed))
        return HAL_ERROR;

    for (Wheel wheel = LEFT_REAR; wheel < WHEEL_COUNT; ++wheel)
    {
        const WheelConfig *config = &wheels[wheel];
        chassis_dbg_motor_id = config->address;
        HAL_StatusTypeDef status = ZDT_Stepper_ReadPosition(config->address, &startCounts[wheel]);
        if (status != HAL_OK)
        {
            return status;
        }

        int32_t signedPulses = (int32_t)lroundf(mixed[wheel]);
        uint8_t direction = config->forwardDirection;
        if (signedPulses < 0)
        {
            direction ^= 1u;
        }
        pulses[wheel] = (uint32_t)(signedPulses < 0 ? -signedPulses : signedPulses);
        status = ZDT_Stepper_QueueRelative(config->address, direction, CHASSIS_SPEED_RPM,
                                           CHASSIS_ACCELERATION, pulses[wheel], firstLeg);
        if (status != HAL_OK)
        {
            return status;
        }
    }

    chassis_dbg_motor_id = 0u;
    if (firstLeg)
    {
        Chassis_WaitUntil(bootMs, CHASSIS_START_MS);
        HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, LED_ON_STATE);
    }
    HAL_StatusTypeDef status = ZDT_Stepper_StartSynchronized();
    if (status != HAL_OK)
    {
        return status;
    }
    return Chassis_WaitForWheels(startCounts, pulses);
}

HAL_StatusTypeDef Chassis_RunStartupDemo(uint32_t bootMs)
{
    Chassis_WaitUntil(bootMs, CHASSIS_DRIVER_READY_MS);
    chassis_dbg_status = Chassis_CheckLinks(bootMs);
    if (chassis_dbg_status != HAL_OK)
    {
        return chassis_dbg_status;
    }

    chassis_dbg_stage = CHASSIS_STAGE_ENABLE;

    for (Wheel wheel = LEFT_REAR; wheel < WHEEL_COUNT; ++wheel)
    {
        chassis_dbg_motor_id = wheels[wheel].address;
        if ((chassis_dbg_motor_flags[wheel] & ZDT_STATUS_STALL_PROTECTION) != 0u)
        {
            chassis_dbg_status = HAL_ERROR;
            return chassis_dbg_status;
        }
        if ((chassis_dbg_motor_flags[wheel] & ZDT_STATUS_ENABLED) != 0u)
        {
            continue;
        }
        chassis_dbg_status = ZDT_Stepper_Enable(wheels[wheel].address, true);
        if (chassis_dbg_status != HAL_OK)
        {
            return chassis_dbg_status;
        }
    }

    for (uint32_t index = 0; index < sizeof(route) / sizeof(route[0]); ++index)
    {
        chassis_dbg_stage = route[index].stage;
        chassis_dbg_status = Chassis_RunLeg(&route[index], bootMs);
        if (chassis_dbg_status != HAL_OK)
        {
            return chassis_dbg_status;
        }
    }

    chassis_dbg_stage = CHASSIS_STAGE_DONE;
    return HAL_OK;
}

/* 比赛路径。每次调用只推进一个状态，四轮均收到预装载确认后才广播同步。 */
typedef enum
{
    PROBE, ENABLE_WHEEL, READ_START, QUEUE, SYNC, CHECK_FLAGS, CHECK_TRAVEL,
    STALL_CLEAR, STALL_RETRY, STALL_QUEUE, SETTLE, COMPLETE
} DrivePhase;

static struct
{
    DrivePhase phase;
    Wheel wheel;
    int64_t start[WHEEL_COUNT];
    int64_t delta[WHEEL_COUNT];
    uint32_t pulses[WHEEL_COUNT];
    uint8_t direction[WHEEL_COUNT];
    uint16_t rpm[WHEEL_COUNT];
    uint8_t reached;
    bool settling;
    bool turning;
    float targetDeg;
    float speedDps;
    float previousError;
    uint8_t corrections;
    uint32_t settledMs;
    uint32_t lastYawMs;
    uint8_t stallRetryCount[WHEEL_COUNT];
    uint8_t stallRetries;
    bool stallResume;
    uint32_t stallClearMs;
    uint32_t retryPulses;
    uint8_t retryDirection;
    int32_t settleTravel[WHEEL_COUNT];
    Wheel pendingWheel;
    int64_t pendingError;
    uint32_t pendingSince;
    DrivePhase stoppedPhase;
} drive;

static BodyMotion lastMotion, integrated;
static bool haveOdometry;

bool Chassis_GetOdometry(BodyMotion *last, BodyMotion *world)
{
    if (!haveOdometry) return false;
    if (last) *last = lastMotion;
    if (world) *world = integrated;
    return true;
}

static const char *Plan(float forwardMm, float leftMm, float angleDeg)
{
    for (Wheel w = LEFT_REAR; w < WHEEL_COUNT; ++w) drive.stallRetryCount[w] = 0u;
    drive.stallRetries = 0u;
    drive.stallResume = false;
    drive.stallClearMs = 0u;
    drive.settling = false;
    drive.pendingWheel = WHEEL_COUNT;
    drive.reached = 0;
    if (forwardMm == 0 && leftMm == 0 && angleDeg == 0)
    {
        drive.phase = COMPLETE;
        return NULL;
    }
    float travel[WHEEL_COUNT];
    float pulsesPerMm = ZDT_PULSES_PER_REVOLUTION * Kin_MotorRevPerMm();
    if (!isfinite(pulsesPerMm) || pulsesPerMm <= 0)
        return "geometry_unset";
    if (!Kin_WheelTravel((BodyMotion){forwardMm, leftMm, angleDeg}, travel))
        return "distance_range";
    float rpm = CHASSIS_SPEED_RPM;
    if (drive.turning)
    {
        float rates[WHEEL_COUNT], scale;
        if (!(drive.speedDps > 0) ||
            !Kin_WheelRpm((BodyMotion){0, 0, drive.speedDps}, rates, &scale) || scale < 1)
            return "speed_range";
        rpm = fabsf(rates[RIGHT_REAR]);
        drive.previousError = fabsf(angleDeg);
    }
    uint32_t longest = 0;
    for (Wheel i = LEFT_REAR; i < WHEEL_COUNT; ++i)
    {
        float pulses = travel[i] * pulsesPerMm;
        if (!(fabsf(pulses) < 10000000.0f)) return "distance_range";
        drive.direction[i] = wheels[i].forwardDirection ^ (pulses < 0);
        drive.pulses[i] = (uint32_t)(fabsf(pulses) + 0.5f);
        if (drive.pulses[i] > longest) longest = drive.pulses[i];
    }
    if (!longest) return "below_resolution";
    if (!drive.turning)
    {
        float required = longest * 60.0f / (ROBOT_TRANSLATE_CRUISE_SEC * ZDT_PULSES_PER_REVOLUTION);
        if (required > rpm) rpm = ceilf(required);
        if (rpm > ROBOT_TRANSLATE_MAX_RPM) rpm = ROBOT_TRANSLATE_MAX_RPM;
    }
    float limit = drive.turning ? ROBOT_DRIVE_MAX_RPM : ROBOT_TRANSLATE_MAX_RPM;
    if (!(rpm >= 0.5f && rpm <= limit)) return "speed_range";
    for (Wheel i = LEFT_REAR; i < WHEEL_COUNT; ++i)
    {
        drive.rpm[i] = (uint16_t)(rpm * drive.pulses[i] / longest + 0.5f);
        if (!drive.rpm[i]) drive.rpm[i] = 1;
    }
    drive.wheel = LEFT_REAR;
    chassis_dbg_online_mask = 0;
    drive.phase = PROBE;
    return NULL;
}

const char *Chassis_BeginMove(float xMeters, float yMeters)
{
    drive.turning = false;
    return Plan(1000.0f * xMeters, 1000.0f * yMeters, 0);
}

const char *Chassis_BeginTurn(float degrees, float degreesPerSec)
{
    HWT101_Sample imu = HWT101_Read(HAL_GetTick());
    if (!imu.yawValid) return "imu_stale";
    drive.turning = true;
    drive.targetDeg = imu.headingDeg + degrees;
    drive.speedDps = degreesPerSec;
    drive.corrections = 0;
    return Plan(0, 0, degrees);
}

HAL_StatusTypeDef Chassis_Stop(void)
{
    drive.stoppedPhase = drive.phase;
    drive.phase = COMPLETE;
    chassis_dbg_motor_id = 0;
    return ZDT_Stepper_Stop(0u);
}

const char *Chassis_StopPhase(uint8_t *address)
{
    static const char *const names[] = {
        "probe", "enable", "read_start", "queue", "sync", "check_flags", "check_travel",
        "stall_clear", "stall_retry", "stall_queue", "settle", "complete"
    };
    *address = drive.stoppedPhase == SYNC ? 0u : wheels[drive.wheel].address;
    return names[drive.stoppedPhase];
}

static int64_t RemainingCounts(Wheel i, int64_t counts)
{
    int64_t expected = (int64_t)drive.pulses[i] * ZDT_POSITION_COUNTS_PER_REV /
                       ZDT_PULSES_PER_REVOLUTION;
    if (drive.direction[i] == ZDT_MOTOR_DIR_CCW) expected = -expected;
    return drive.start[i] + expected - counts;
}

static void PrepareStallRetry(int64_t remaining)
{
    int64_t magnitude = remaining < 0 ? -remaining : remaining;
    drive.retryPulses = (uint32_t)((magnitude * ZDT_PULSES_PER_REVOLUTION +
                                   ZDT_POSITION_COUNTS_PER_REV / 2) / ZDT_POSITION_COUNTS_PER_REV);
    drive.retryDirection = remaining >= 0 ? ZDT_MOTOR_DIR_CW : ZDT_MOTOR_DIR_CCW;
    drive.phase = STALL_QUEUE;
}

static bool CruiseWheel(Wheel i)
{
    return !drive.turning && drive.pulses[i] >= ZDT_PULSES_PER_REVOLUTION;
}

/* 按命令方向报告偏差，正值表示多走，负值表示少走。 */
bool Chassis_TravelError(uint8_t *address, int32_t *error)
{
    if (!drive.reached) return false;
    int64_t largest = CHASSIS_TRAVEL_TOL_COUNTS;
    for (Wheel i = LEFT_REAR; i < WHEEL_COUNT; ++i)
    {
        int64_t remaining = RemainingCounts(i, drive.start[i] + chassis_dbg_travel[i]);
        int64_t magnitude = remaining < 0 ? -remaining : remaining;
        if (magnitude <= largest) continue;
        largest = magnitude;
        *address = wheels[i].address;
        *error = (int32_t)(drive.direction[i] == ZDT_MOTOR_DIR_CW ? -remaining : remaining);
    }
    return largest > CHASSIS_TRAVEL_TOL_COUNTS;
}

/* 以首个样本为基准，避免把低速爬行误判为静止。其余三轮必须持续在窗口内。 */
static bool IsolatedWheelStopped(Wheel i, int64_t remaining, uint32_t now)
{
    const uint8_t mask = ZDT_STATUS_ENABLED | ZDT_STATUS_STALL | ZDT_STATUS_STALL_PROTECTION;
    if (!CruiseWheel(i) ||
        drive.reached != (ALL_WHEELS ^ (1u << i)) ||
        (chassis_dbg_motor_flags[i] & mask) != ZDT_STATUS_ENABLED)
    {
        drive.pendingWheel = WHEEL_COUNT;
        return false;
    }
    if (drive.pendingWheel != i || remaining < drive.pendingError - CHASSIS_STILL_COUNTS ||
        remaining > drive.pendingError + CHASSIS_STILL_COUNTS)
    {
        drive.pendingWheel = i;
        drive.pendingError = remaining;
        drive.pendingSince = now;
        return false;
    }
    return now - drive.pendingSince >= CHASSIS_SETTLE_MS;
}

static HAL_StatusTypeDef CheckHeading(HWT101_Sample imu, uint32_t now, const char **reason)
{
    /* 电机到位以后再等一帧，避免把最后一帧运动中的航向当成最终角度。 */
    if (now - drive.settledMs < 50u || imu.yawMs == drive.lastYawMs) return HAL_BUSY;
    float error = drive.targetDeg - imu.headingDeg;
    if (fabsf(error) <= ROBOT_TURN_TOL_DEG) return HAL_OK;
    if (drive.corrections >= 3 || fabsf(error) > drive.previousError + 0.5f)
    {
        *reason = "yaw_not_converging";
        return HAL_ERROR;
    }
    ++drive.corrections;
    *reason = Plan(0, 0, error);
    return *reason ? HAL_ERROR : HAL_BUSY;
}

HAL_StatusTypeDef Chassis_Poll(const char **reason)
{
    uint32_t now = HAL_GetTick();
    HWT101_Sample imu = HWT101_Read(now);
    if (drive.turning && !imu.yawValid)
    {
        *reason = "imu_stale";
        return HAL_ERROR;
    }
    Wheel i = drive.wheel;
    uint8_t address = wheels[i].address;
    uint8_t flags;
    int64_t counts;
    HAL_StatusTypeDef status;
    chassis_dbg_motor_id = address;
    switch (drive.phase)
    {
        case PROBE:
        case CHECK_FLAGS:
            status = ZDT_PollFlags(address, &flags);
            if (status != HAL_OK) break;
            chassis_dbg_online_mask |= 1u << i;
            chassis_dbg_motor_flags[i] = flags;
            if (flags & ZDT_STATUS_STALL_PROTECTION)
            {
                uint8_t bit = (uint8_t)(1u << i);
                /* 启动/换向瞬间偶发保护时先清除保护并补发剩余行程；
                 * 每个轮子最多重试两次，仍报保护才判为真实堵转。 */
                if (drive.phase == CHECK_FLAGS && drive.stallRetryCount[i] < 2u &&
                    drive.stallRetries < 6u)
                {
                    ++drive.stallRetryCount[i];
                    ++drive.stallRetries;
                    drive.reached &= (uint8_t)~bit;
                    drive.settling = false;
                    drive.pendingWheel = WHEEL_COUNT;
                    drive.stallResume = true;
                    drive.phase = STALL_CLEAR;
                    break;
                }
                if (drive.phase == PROBE && drive.stallRetries < 6u)
                {
                    ++drive.stallRetries;
                    drive.stallResume = false;
                    drive.phase = STALL_CLEAR;
                    break;
                }
                *reason = "stall";
                return HAL_ERROR;
            }
            if (drive.phase == PROBE)
            {
                drive.phase = (flags & ZDT_STATUS_ENABLED) ? READ_START : ENABLE_WHEEL;
            }
            else if (!(flags & ZDT_STATUS_ENABLED))
            {
                *reason = "motor_disabled";
                return HAL_ERROR;
            }
            else
            {
                /* 驱动器在目标附近微调时到位标志可能暂时不置位；
                 * 始终读回位置按容差核对，避免一直停在状态轮询直到超时。 */
                drive.phase = CHECK_TRAVEL;
            }
            break;
        case ENABLE_WHEEL:
            status = ZDT_PollEnable(address);
            if (status == HAL_OK) drive.phase = READ_START;
            break;
        case READ_START:
            status = ZDT_PollPosition(address, &drive.start[i]);
            if (status == HAL_OK) drive.phase = QUEUE;
            break;
        case QUEUE:
            status = ZDT_PollQueue(address, drive.direction[i], drive.rpm[i],
                                   CHASSIS_ACCELERATION, drive.pulses[i]);
            if (status == HAL_OK)
            {
                drive.wheel = (i + 1) % WHEEL_COUNT;
                drive.phase = drive.wheel == LEFT_REAR ? SYNC : PROBE;
            }
            break;
        case SYNC:
            status = ZDT_PollSync();
            if (status == HAL_OK) drive.phase = CHECK_FLAGS;
            break;
        case CHECK_TRAVEL:
        {
            status = ZDT_PollPosition(address, &counts);
            if (status != HAL_OK) break;
            chassis_dbg_travel[i] = (int32_t)(counts - drive.start[i]);
            int64_t remaining = RemainingCounts(i, counts);
            int64_t error = remaining < 0 ? -remaining : remaining;
            bool cruise = CruiseWheel(i) && !(chassis_dbg_motor_flags[i] & ZDT_STATUS_STALL);
            if (error <= (cruise ? CHASSIS_CRUISE_TOL_COUNTS : CHASSIS_TRAVEL_TOL_COUNTS))
            {
                if (drive.pendingWheel == i) drive.pendingWheel = WHEEL_COUNT;
                drive.delta[i] = wheels[i].forwardDirection == ZDT_MOTOR_DIR_CW
                               ? counts - drive.start[i] : drive.start[i] - counts;
                drive.reached |= 1u << i;
                if (drive.reached == ALL_WHEELS)
                {
                    int64_t drift = (int64_t)chassis_dbg_travel[i] - drive.settleTravel[i];
                    if (!drive.settling || (error > CHASSIS_TRAVEL_TOL_COUNTS &&
                        (drift < -CHASSIS_STILL_COUNTS || drift > CHASSIS_STILL_COUNTS)))
                    {
                        drive.settling = true;
                        drive.settledMs = now;
                        for (Wheel j = LEFT_REAR; j < WHEEL_COUNT; ++j)
                            drive.settleTravel[j] = chassis_dbg_travel[j];
                    }
                    else if (i == RIGHT_FRONT && now - drive.settledMs >= CHASSIS_SETTLE_MS)
                    {
                        haveOdometry = Kin_FromCounts(drive.delta, ZDT_POSITION_COUNTS_PER_REV, &lastMotion)
                                       && Kin_Integrate(&integrated, lastMotion);
                        drive.phase = drive.turning ? SETTLE : COMPLETE;
                        drive.lastYawMs = imu.yawMs;
                        drive.settledMs = now;
                        break;
                    }
                }
            }
            else
            {
                drive.reached &= ~(1u << i);
                drive.settling = false;
                if (IsolatedWheelStopped(i, remaining, now))
                {
                    *reason = "position_error";
                    return HAL_ERROR;
                }
            }
            drive.phase = CHECK_FLAGS;
            drive.wheel = (i + 1) % WHEEL_COUNT;
            break;
        }
        case STALL_CLEAR:
            status = ZDT_PollClearStall(address);
            if (status == HAL_OK)
            {
                drive.stallClearMs = HAL_GetTick();
                drive.phase = STALL_RETRY;
            }
            break;
        case STALL_RETRY:
            if (now - drive.stallClearMs < 30u) return HAL_BUSY;
            if (!drive.stallResume)
            {
                drive.phase = PROBE;
                return HAL_BUSY;
            }
            status = ZDT_PollPosition(address, &counts);
            if (status != HAL_OK) break;
            chassis_dbg_travel[i] = (int32_t)(counts - drive.start[i]);
            if (TravelMatches(counts - drive.start[i], drive.pulses[i]))
            {
                drive.delta[i] = wheels[i].forwardDirection == ZDT_MOTOR_DIR_CW
                               ? counts - drive.start[i] : drive.start[i] - counts;
                drive.reached |= 1u << i;
                drive.phase = CHECK_FLAGS;
                drive.wheel = (i + 1) % WHEEL_COUNT;
                break;
            }
            PrepareStallRetry(RemainingCounts(i, counts));
            break;
        case STALL_QUEUE:
            status = ZDT_PollMoveRelative(address, drive.retryDirection, drive.rpm[i],
                                          CHASSIS_ACCELERATION, drive.retryPulses);
            if (status == HAL_OK)
            {
                drive.reached &= (uint8_t)~(1u << i);
                drive.phase = CHECK_FLAGS;
                drive.wheel = (i + 1) % WHEEL_COUNT;
            }
            break;
        case SETTLE:
            return CheckHeading(imu, now, reason);
        case COMPLETE:
            chassis_dbg_motor_id = 0;
            return HAL_OK;
        default:
            *reason = "drive_state";
            return HAL_ERROR;
    }
    if (status == HAL_BUSY || status == HAL_OK) return HAL_BUSY;
    *reason = status == HAL_TIMEOUT ? "motor_timeout" : "motor_uart";
    return status;
}
