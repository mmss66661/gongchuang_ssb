#include "calibration_store.h"
#include "arm_travel.h"
#include "kinematics.h"
#include "main.h"
#include <string.h>

/* 标定区由对应芯片的链接脚本保留。只追加，最后写入提交标记。断电留下的半条记录会被跳过。
 * 直线轴数据和各个舵机位置使用独立标签，共用同样长度的记录，兼容原来的标定区。 */
extern const uint32_t _calib_start[], _calib_end[];
enum { TAG, MIN_MM, MAX_MM, SCALE, CHECKSUM, COMMIT, RECORD_WORDS };
#define RECORD_TAG 0x41520200u
#define PROJECTED_X_TAG 0x41520300u
#define RECORD_VALID 0x43414c31u
#define TRAY_TAG_V2  0x54520100u
#define GRIP_TAG_V4  0x53560400u
#define GRIP_CLEAR   (GRIP_TAG_V4 | 0xffu)
#define CAMERA_TAG (0x43410100u | (ROBOT_X_ID << 4) | ROBOT_Z_ID)
static CameraPose camera;
static bool cameraSaved;
static uintptr_t nextAddress;
static uint16_t angles[SERVO_POINTS];
static bool gripDefaults;
/* 新料盘使用实测三槽，忽略前一版试调记录。夹爪保留独立标签。 */
static uint32_t ServoTag(ServoPoint point)
{
    return (Servo_ForPoint(point) == SERVO_GRIP ? GRIP_TAG_V4 : TRAY_TAG_V2) + point;
}

static void ForgetGrip(void)
{
    gripDefaults = false;
    for (unsigned i = GRIP_OPEN; i <= GRIP_TIGHT; ++i) angles[i] = SERVO_UNSET;
}

bool CalibrationStore_GripReady(void)
{
    uint16_t open = CalibrationStore_GetAngle(GRIP_OPEN);
    uint16_t partial = CalibrationStore_GetAngle(GRIP_PARTIAL);
    uint16_t close = CalibrationStore_GetAngle(GRIP_CLOSE);
    if (open == SERVO_UNSET || partial == SERVO_UNSET || close == SERVO_UNSET) return false;
    return open > partial && partial > close;
}

/* 同一地址换轴后，原来测量的高度和半径不再通用。旧记录保留在 Flash。 */
static uint32_t AxisTag(const ArmAxis *axis)
{
    if (axis->address == ROBOT_X_ID) return PROJECTED_X_TAG | axis->address;
    uint32_t role = axis->address == ROBOT_Z_ID ? 0x80u : 0u;
    return RECORD_TAG | role | axis->address;
}

static uint32_t Checksum(const uint32_t *words)
{
    uint32_t hash = 2166136261u;
    for (unsigned i = 0; i < CHECKSUM; ++i) hash = (hash ^ words[i]) * 16777619u;
    return hash;
}

static void Restore(const uint32_t *record, ArmAxis *axis)
{
    bool oldX = axis->address == ROBOT_X_ID && record[TAG] == (RECORD_TAG | ROBOT_X_ID);
    if (!oldX && record[TAG] != AxisTag(axis)) return;
    ArmAxis restored = *axis;
    memcpy(&restored.minMm, record + MIN_MM, sizeof(float));
    memcpy(&restored.maxMm, record + MAX_MM, sizeof(float));
    memcpy(&restored.mmPerRev, record + SCALE, sizeof(float));
    /* 旧版 X 存的是半径差/圈。按同一对实测端点换算，只读不改旧记录。 */
    if (oldX && restored.minMm < restored.maxMm)
    {
        float a = Kin_Projection(restored.minMm, GEO_TIP_SIDE_MM);
        float b = Kin_Projection(restored.maxMm, GEO_TIP_SIDE_MM);
        restored.mmPerRev *= (b - a) / (restored.maxMm - restored.minMm);
    }
    if (isfinite(restored.minMm) && isfinite(restored.maxMm) && restored.minMm < restored.maxMm &&
        isfinite(restored.mmPerRev) && restored.mmPerRev != 0)
    {
        restored.zeroMm = NAN;
        *axis = restored;
    }
}

void CalibrationStore_Load(ArmAxis *z, ArmAxis *x)
{
    uint32_t record[RECORD_WORDS];
    for (unsigned p = 0; p < SERVO_POINTS; ++p) angles[p] = SERVO_UNSET;
    gripDefaults = true;
    cameraSaved = false;
    nextAddress = (uintptr_t)_calib_start;
    while (nextAddress + sizeof(record) <= (uintptr_t)_calib_end)
    {
        memcpy(record, (const void *)nextAddress, sizeof(record));
        unsigned i = 0;
        while (i < RECORD_WORDS && record[i] == UINT32_MAX) ++i;
        if (i == RECORD_WORDS) break;
        if (record[COMMIT] == RECORD_VALID && record[CHECKSUM] == Checksum(record))
        {
            Restore(record, z);
            Restore(record, x);
            if (record[TAG] == CAMERA_TAG && record[1] <= UINT16_MAX && record[2] <= UINT16_MAX)
            {
                CameraPose pose = {(uint16_t)record[1], (uint16_t)record[2], 0};
                memcpy(&pose.yawDeg, &record[3], sizeof(float));
                if (CameraPoseAllowed(pose)) { camera = pose; cameraSaved = true; }
            }
            uint32_t index = record[TAG] & 0xffu;
            if (record[TAG] == GRIP_CLEAR) ForgetGrip();
            else if (index < SERVO_POINTS && record[TAG] == ServoTag((ServoPoint)index) &&
                     record[1] < SERVO_UNSET &&
                     Servo_InRange(Servo_ForPoint((ServoPoint)index), (int)record[1]))
                angles[index] = (uint16_t)record[1];
        }
        nextAddress += sizeof(record);
    }
}

static bool Append(uint32_t record[RECORD_WORDS])
{
    const size_t bytes = RECORD_WORDS * sizeof(uint32_t);
    if (nextAddress < (uintptr_t)_calib_start || nextAddress + bytes > (uintptr_t)_calib_end)
        return false;
    record[CHECKSUM] = Checksum(record);
    record[COMMIT] = RECORD_VALID;
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
#if defined(STM32F103xE)
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPERR);
#else
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                           FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
#endif
    unsigned i;
    for (i = 0; i < RECORD_WORDS; ++i)
    {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, nextAddress + i * sizeof(uint32_t),
                              record[i]) != HAL_OK) break;
    }
    HAL_FLASH_Lock();
#if !defined(STM32F103xE)
    FLASH_FlushCaches();
#endif
    bool saved = i == RECORD_WORDS && memcmp((const void *)nextAddress, record, bytes) == 0;
    /* 首字写失败且仍为空时复用这一位置，避免重启扫描遇到空洞提前结束。 */
    if (*(const volatile uint32_t *)nextAddress != UINT32_MAX) nextAddress += bytes;
    return saved;
}

bool CalibrationStore_ReadCamera(CameraPose *pose)
{
    if (!cameraSaved) return false;
    if (pose) *pose = camera;
    return true;
}

bool CalibrationStore_SaveCamera(CameraPose pose)
{
    if (!CameraPoseAllowed(pose)) return false;
    uint32_t record[RECORD_WORDS] = {CAMERA_TAG, pose.x, pose.z};
    memcpy(&record[3], &pose.yawDeg, sizeof(float));
    if (!Append(record)) return false;
    camera = pose;
    cameraSaved = true;
    return true;
}

bool CalibrationStore_Save(const ArmAxis *axis)
{
    uint32_t record[RECORD_WORDS] = {AxisTag(axis)};
    memcpy(record + MIN_MM, &axis->minMm, sizeof(float));
    memcpy(record + MAX_MM, &axis->maxMm, sizeof(float));
    memcpy(record + SCALE, &axis->mmPerRev, sizeof(float));
    return Append(record);
}
uint16_t CalibrationStore_GetAngle(ServoPoint point)
{
    if ((unsigned)point >= SERVO_POINTS) return SERVO_UNSET;
    if (angles[point] != SERVO_UNSET) return angles[point];
    if (point == TRAY_FIRST) return ARM_TRAY_FIRST_DEG;
    if (point == TRAY_SECOND) return ARM_TRAY_SECOND_DEG;
    if (point == TRAY_THIRD) return ARM_TRAY_THIRD_DEG;
    if (!gripDefaults) return SERVO_UNSET;
    switch (point)
    {
        case GRIP_OPEN: return ARM_GRIP_MAX_DEG;
        case GRIP_PARTIAL: return ARM_GRIP_HALF_DEG;
        case GRIP_CLOSE: return 0;
        default: return SERVO_UNSET;
    }
}

bool CalibrationStore_AngleSaved(ServoPoint point)
{
    return (unsigned)point < SERVO_POINTS && angles[point] != SERVO_UNSET;
}

bool CalibrationStore_ClearGrip(void)
{
    /* 清空操作只追加一条记录。写入中断时沿用上次完整的标定，不整页擦除。 */
    for (unsigned i = GRIP_OPEN; i <= GRIP_TIGHT; ++i)
    {
        if (CalibrationStore_GetAngle((ServoPoint)i) == SERVO_UNSET) continue;
        uint32_t record[RECORD_WORDS] = {GRIP_CLEAR};
        if (!Append(record)) return false;
        ForgetGrip();
        break;
    }
    return true;
}

bool CalibrationStore_SaveAngle(ServoPoint point, uint16_t degrees)
{
    if ((unsigned)point >= SERVO_POINTS || !Servo_InRange(Servo_ForPoint(point), degrees))
        return false;
    if (angles[point] == degrees) return true;
    uint32_t record[RECORD_WORDS] = {ServoTag(point), degrees};
    if (!Append(record)) return false;
    angles[point] = degrees;
    return true;
}
