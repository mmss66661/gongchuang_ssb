#include "display_layout.h"
#include "robot_devices.h"
#include "arm_calibration.h"
#include "arm_encoder.h"
#include "arm_demo.h"
#include "calibration_store.h"
#include "robot_config.h"
#include "hwt101.h"
#include "damiao.h"
#include "zdt_stepper.h"
#include "status_font.h"
#include "status_hanzi.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* 每行 24 像素。字模按像素摆放，刷新时只读取本帧快照。 */
enum Color
{
    PAPER = 0x0863, STRIPE = 0x10c5, RULE = 0x2209, LABEL = 0xb67b,
    WHITE = 0xffff, GREEN = 0x47d2, AMBER = 0xfe47, RED = 0xfaea, CYAN = 0x461f
};

typedef struct
{
    uint8_t x;
    uint8_t width;
    uint16_t color;
    const void *bitmap;
} Glyph;

typedef struct
{
    Glyph glyphs[30];
    unsigned used;
} Line;

static Line screen[10];
static bool calibrationFrame;

static uint16_t Pixel(uint16_t rgb)
{
    return (uint16_t)((rgb << 8) | (rgb >> 8));
}

static void Text(unsigned line, unsigned x, const char *text, uint16_t color)
{
    Line *dst = &screen[line];
    while (*text && dst->used < 30)
    {
        unsigned char c = *text;
        const void *bitmap;
        unsigned width;
        if (c >= ' ' && c <= 'Z')
        {
            bitmap = statusFont[c - ' '];
            width = 8;
            ++text;
        }
        else
        {
            /* 这里只接收固件内置的简体中文标签，每个汉字占 3 个 UTF-8 字节。 */
            const char *entry = strstr(hanziKeys, (char[4]){text[0], text[1], text[2], 0});
            if (!entry) return;
            bitmap = hanziRows[(entry - hanziKeys) / 3];
            width = 16;
            text += 3;
        }
        if (x + width > STATUS_SIZE) return;
        dst->glyphs[dst->used++] = (Glyph){x, width, Pixel(color), bitmap};
        x += width;
    }
}

static void Angle(unsigned x, const char *label, bool valid, float degrees)
{
    Text(1, x, label, LABEL);
    if (!valid || !isfinite(degrees) || fabsf(degrees) > 9999.9f)
    {
        Text(1, x + 43, "--", AMBER);
        return;
    }
    char value[16];
    unsigned tenths = (unsigned)(fabsf(degrees) * 10.0f + 0.5f);
    snprintf(value, sizeof(value), "%c%u.%u度", tenths && degrees < 0 ? '-' : '+', tenths / 10, tenths % 10);
    Text(1, x + 37, value, CYAN);
}

static void Motor(unsigned address, const char *label)
{
    unsigned index = address - 1u;
    unsigned line = 2 + index / 2u;
    unsigned x = index % 2u ? 125u : 5u;
    char number[] = {(char)('0' + address), 0};
    Text(line, x, number, CYAN);
    ZDT_Feedback motor = ZDT_GetFeedback(address);
    bool stalled = motor.online && (motor.flags & (ZDT_STATUS_STALL | ZDT_STATUS_STALL_PROTECTION));
    Text(line, x + 13, stalled ? "堵转" : label, stalled ? RED : WHITE);
    unsigned value = x + 63;
    if (!motor.queried) Text(line, value, "查询中", LABEL);
    else if (!motor.online) Text(line, value, "离线", RED);
    else if (motor.flags & ZDT_STATUS_ENABLED) Text(line, value, "已使能", GREEN);
    else Text(line, value, "未使能", AMBER);
}

static void Joint(DmFeedback dm)
{
    Text(5, 5, "达妙", LABEL);
    if (dm.busFault) Text(5, 45, "总线故障", RED);
    else if (!dm.online) Text(5, 45, "离线", RED);
    else if (dm.state > 1)
    {
        static const char *const faults[] = {
            "过压", "欠压", "过流", "驱动过热", "电机过热", "通信超时", "过载", "故障"
        };
        Text(5, 45, faults[dm.state - 8u], RED);
    }
    else Text(5, 45, dm.state ? "已使能" : "未使能", dm.state ? GREEN : AMBER);

    Text(5, 125, "模式", LABEL);
    if (!dm.online) Text(5, 163, "--", LABEL);
    else Text(5, 163, dm.positionMode ? "位置速度" : "待确认", dm.positionMode ? GREEN : AMBER);

    char temp[12];
    Text(6, 5, "电机温度", LABEL);
    Text(6, 125, "驱动温度", LABEL);
    if (dm.online)
    {
        snprintf(temp, sizeof(temp), "%u度", (unsigned)dm.rotorC);
        Text(6, 76, temp, WHITE);
        snprintf(temp, sizeof(temp), "%u度", (unsigned)dm.mosC);
        Text(6, 196, temp, WHITE);
    }
    else
    {
        Text(6, 76, "--", LABEL);
        Text(6, 196, "--", LABEL);
    }
}

static void Measurement(unsigned line, const char *label, float mm)
{
    char value[32];
    int32_t tenth = (int32_t)lroundf(mm * 10.0f);
    unsigned magnitude = tenth < 0 ? (unsigned)-tenth : (unsigned)tenth;
    snprintf(value, sizeof(value), "%s%u.%u MM", tenth < 0 ? "-" : "",
             magnitude / 10u, magnitude % 10u);
    Text(line, 6, label, LABEL);
    Text(line, 104, value, WHITE);
}

/* 未收到新鲜的 31 回包时显示 --，不把通信失败记成 0。 */
static void EncoderValue(unsigned row, unsigned x, uint8_t id)
{
    uint16_t phase;
    char value[8];
    if (ArmEncoder_Get(id, &phase))
    {
        snprintf(value, sizeof(value), "%u", (unsigned)phase);
        Text(row, x, value, CYAN);
    }
    else Text(row, x, "--", AMBER);
}

static void EncoderRow(unsigned row)
{
    Text(row, 5, "X单圈", LABEL);
    EncoderValue(row, 60, ROBOT_X_ID);
    Text(row, 125, "Z单圈", LABEL);
    EncoderValue(row, 180, ROBOT_Z_ID);
}
static void ServoScreen(const CalView *cal)
{
    static const char *const names[SERVO_POINTS] = {
        "张开", "半开", "夹紧", "紧夹", "槽位 1", "槽位 2", "槽位 3"
    };
    char value[40];
    ServoId id = Servo_ForPoint(cal->servoPoint);
    uint16_t saved = CalibrationStore_GetAngle(cal->servoPoint);
    uint16_t sent = Servo_Commanded(id);
    Text(0, 6, id == SERVO_GRIP ? "夹爪 PB6" : "料盘 PB7", CYAN);
    Text(0, 129, names[cal->servoPoint], WHITE);
    snprintf(value, sizeof(value), "%s %u度   %u US", id == SERVO_GRIP ? "开度" : "设定",
             (unsigned)cal->servoAngle,
             (unsigned)Servo_PulseUs(id, cal->servoAngle));
    Text(2, 6, value, WHITE);
    if (saved == SERVO_UNSET) strcpy(value, "未标定");
    else snprintf(value, sizeof(value), "%s %u度",
                  CalibrationStore_AngleSaved(cal->servoPoint) ? "保存" : "预设", (unsigned)saved);
    Text(3, 6, value, LABEL);
    if (sent == SERVO_UNSET) strcpy(value, "未输出");
    else snprintf(value, sizeof(value), "指令 %u度", (unsigned)sent);
    Text(3, 120, value, CYAN);
    Text(4, 6, id == SERVO_GRIP ? "K1/K2 切换  K3长按清空" : "K1/K2 切换位置", LABEL);
    Text(5, 6, id == SERVO_GRIP ? "K5 张开+  K6 收紧-" : "K5 加1度   K6 减1度", WHITE);
    Text(6, 6, "K7 短按试转 长按保存", GREEN);
    Text(7, 6, !cal->servoPreview ? (id == SERVO_GRIP ? "先调角度再试转" : "试转前先移开机械臂") :
         Servo_Busy(id) ? "指令执行中" : "微调时同步输出", AMBER);
    if (cal->notice) Text(8, 6, cal->notice, AMBER);
    else if (id == SERVO_GRIP)
    {
        if (CalibrationStore_GripReady()) Text(8, 6, "开合三档已设定", GREEN);
        else if (CalibrationStore_GetAngle(GRIP_OPEN) != SERVO_UNSET &&
                 CalibrationStore_GetAngle(GRIP_PARTIAL) != SERVO_UNSET &&
                 CalibrationStore_GetAngle(GRIP_CLOSE) != SERVO_UNSET)
            Text(8, 6, "需张开>半开>夹紧", AMBER);
        else Text(8, 6, "待标定 张开 半开 夹紧", LABEL);
    }
    Text(9, 6, "K8 停止并返回", LABEL);
}

static void CalibrationScreen(const CalView *cal)
{
    char value[32];
    for (unsigned i = 0; i < 8; ++i)
    {
        char key[] = {'K', (char)('1' + i), 0};
        Text(1, 7 + 30 * i, key, cal->pressedKeys & (1u << i) ? GREEN : LABEL);
    }
    if (cal->page == CAL_GRIP_CLEAR)
    {
        Text(0, 6, "夹爪重新标定", CYAN);
        Text(3, 6, "清空夹爪四档角度?", AMBER);
        Text(4, 6, "保留料盘及 X Z 标定", WHITE);
        Text(6, 6, "K7 确认清空", RED);
        Text(7, 6, "K8 取消", GREEN);
        return;
    }
    if (cal->page == CAL_SERVO)
    {
        ServoScreen(cal);
        return;
    }
    Text(0, 6, "机械臂标定", CYAN);
    Text(9, 6, cal->page == CAL_SELECT ? "K8 退出标定" : "K8 返回选轴", LABEL);
    if (cal->page == CAL_CAMERA)
    {
        Text(0, 136, "相机位置", CYAN);
        EncoderRow(2);
        DmFeedback dm = DM_Read();
        if (dm.angleValid)
        {
            int v = (int)lroundf(dm.positionRad * 572.9577951f);
            snprintf(value, sizeof(value), "YAW %c%d.%d度", v < 0 ? '-' : '+',
                     (v < 0 ? -v : v) / 10, (v < 0 ? -v : v) % 10);
            Text(3, 6, value, WHITE);
        }
        else Text(3, 6, "达妙无反馈", AMBER);
        CameraPose p;
        if (CalibrationStore_ReadCamera(&p))
        {
            snprintf(value, sizeof(value), "X %u  Z %u", (unsigned)p.x, (unsigned)p.z);
            Text(4, 6, value, GREEN);
            int v = (int)lroundf(-p.yawDeg * 10);
            snprintf(value, sizeof(value), "保存 YAW -%d.%d度", v / 10, v % 10);
            Text(5, 6, value, GREEN);
        }
        else Text(4, 6, "未标定", AMBER);
        Text(6, 6, "K7 长按保存相机位置", WHITE);
        Text(7, 6, "K7 短按确认基准", LABEL);
        Text(8, 6, cal->notice ? cal->notice :
             (Calibration_CameraReady() ? "基准已确认" : "待确认基准"), AMBER);
        return;
    }
    if (cal->page == CAL_SELECT)
    {
        Text(2, 6, "K5 夹爪   K6 料盘", CYAN);
        Text(3, 6, "K1/2  Z", WHITE);
        Text(4, 6, "K3/4  X", WHITE);
        Text(5, 6, "K1 上升   K2 下降", WHITE);
        Text(6, 6, "K3 伸出   K4 收回", WHITE);
        Text(7, 6, "K7 相机位置", GREEN);
        Text(8, 6, "先托住升降滑台", AMBER);
        snprintf(value, sizeof(value), "ID %u", (unsigned)lift.address);
        Text(3, 88, value, CYAN);
        snprintf(value, sizeof(value), "ID %u", (unsigned)reach.address);
        Text(4, 88, value, CYAN);
        Text(3, 133, "单圈", LABEL);
        Text(4, 133, "单圈", LABEL);
        EncoderValue(3, 178, ROBOT_Z_ID);
        EncoderValue(4, 178, ROBOT_X_ID);
        return;
    }
    bool z = cal->axis == &lift;
    snprintf(value, sizeof(value), "ID %u  %s", (unsigned)cal->axis->address,
             z ? "Z升降" : "X伸缩");
    Text(0, 132, value, WHITE);
    switch (cal->page)
    {
        case CAL_EXISTING:
        case CAL_REVIEW:
        case CAL_DONE:
        {
            const ArmAxis *axis = cal->page == CAL_REVIEW ? &cal->candidate : cal->axis;
            Measurement(2, "下限", axis->minMm);
            Measurement(3, "上限", axis->maxMm);
            Measurement(4, "每圈行程", axis->mmPerRev);
            Measurement(5, "总行程", axis->maxMm - axis->minMm);
            if (cal->page == CAL_EXISTING)
            {
                Text(6, 6, "K5/K6 切换  K7 确认", LABEL);
                Text(7, 6, cal->newCalibration ? "重新两点标定" : "对齐已有下限", GREEN);
            }
            else if (cal->page == CAL_REVIEW)
            {
                Text(6, 6, "负数表示方向反向", LABEL);
                Text(7, 6, "K7 保存标定", GREEN);
            }
            else Text(7, 6, "K7 返回选轴", GREEN);
            break;
        }
        case CAL_LOW:
        case CAL_HIGH:
        case CAL_REFERENCE:
            if (cal->page == CAL_REFERENCE) Measurement(2, "对齐下限", cal->axis->minMm);
            else if (cal->page == CAL_LOW) Text(2, 6, z ? "点动至安全低位" : "点动至安全内端", WHITE);
            else Text(2, 6, z ? "点动至安全高位" : "点动至安全外端", WHITE);
            EncoderRow(3);
            Text(4, 6, cal->enabled ? "已使能" : "未使能", cal->enabled ? GREEN : AMBER);
            if (cal->moving && cal->jogRpm)
            {
                snprintf(value, sizeof(value), "指令 %u RPM", (unsigned)cal->jogRpm);
                Text(4, 116, value, AMBER);
            }
            else Text(4, 116, cal->moving ? "点动中" : "已停止", cal->moving ? AMBER : LABEL);
            Text(5, 6, z ? "K1 上升   K2 下降" : "K3 伸出   K4 收回", WHITE);
            Text(6, 6, "松手停止 最长五秒", LABEL);
            Text(7, 6, cal->enabled ? "K7 记录毫米标定点" : "K7 使能", GREEN);
            if (!cal->notice) Text(8, 6, "单圈原值 0 - 65535", LABEL);
            break;
        case CAL_LOW_MM:
        case CAL_HIGH_MM:
            Text(2, 6, z ? "输入夹持点离地高度" : "输入夹持点回转半径", WHITE);
            Measurement(4, cal->page == CAL_LOW_MM ? "下限" : "上限", cal->tenthsMm * 0.1f);
            Text(5, 6, "K5 加   K6 减", WHITE);
            Text(6, 6, "短按 0.1 长按加速", LABEL);
            Text(7, 6, "K7 确认数值", GREEN);
            break;
        case CAL_FAULT:
            Text(3, 6, "标定中断", RED);
            if (cal->faultCommand)
            {
                snprintf(value, sizeof(value), "命令 %02X", (unsigned)cal->faultCommand);
                Text(4, 6, value, LABEL);
                if (cal->faultData >= 0)
                    snprintf(value, sizeof(value), "返回 %02X", (unsigned)cal->faultData);
                else if (cal->jogExpected) strcpy(value, "返回 超时");
                else if (cal->faultCommand == 0xfd) strcpy(value, "返回 异常");
                else strcpy(value, "返回 --");
                Text(4, 119, value, AMBER);
            }
            if (cal->jogExpected)
            {
                snprintf(value, sizeof(value), "预期计数 %ld", (long)cal->jogExpected);
                Text(5, 6, value, WHITE);
                if (cal->jogMeasured > INT32_MAX || cal->jogMeasured < INT32_MIN)
                    strcpy(value, "实测计数 超出范围");
                else snprintf(value, sizeof(value), "实测计数 %ld", (long)cal->jogMeasured);
                Text(6, 6, value, CYAN);
            }
            Text(7, 6, "K7 返回选轴", LABEL);
            break;
        default:
            break;
    }
    if (cal->notice) Text(8, 6, cal->notice, cal->page == CAL_DONE ? GREEN : AMBER);
}

static void DemoStatus(void)
{
    static const char *const stages[] = {
        [DEMO_CHECK]="上电检查", [HOME_Z]="归位1 Z升降", [HOME_X]="归位2 X伸缩",
        [HOME_TRAY]="归位3 料盘", [HOME_YAW]="归位4 达妙", [HOME_GRIP]="归位5 夹爪",
        [LIFT_EMPTY]="抬升至64000", [APPROACH_PICK]="对准取料点", [LOWER_PICK]="下降取料",
        [GRASP]="夹紧物料", [LIFT_LOAD]="带料抬升", [APPROACH_TRAY]="对准料盘",
        [LOWER_TRAY]="下降放料", [DROP_LOAD]="张开放料", [CLEAR_TRAY]="抬升避让",
        [NEXT_SLOT]="料盘换槽", [DEMO_READY]="等待下一件", [DEMO_FULL]="料盘已满"
    };
    const DemoView *demo = ArmDemo_View();
    bool fault = demo->stage == DEMO_FAULT;
    DemoStage stage = fault ? demo->failedStage : demo->stage;
    Text(0, 5, fault ? "已停止" : "机械臂", fault ? RED : LABEL);
    Text(0, 73, stages[stage], fault ? AMBER : CYAN);
    if (fault)
    {
        Text(8, 5, demo->fault, RED);
        Text(9, 5, "松手再按K8退出", LABEL);
        return;
    }
    char value[32];
    uint16_t deg = Servo_Commanded(SERVO_TRAY);
    if (deg != SERVO_UNSET)
        snprintf(value, sizeof(value), "料盘 %u US", (unsigned)Servo_PulseUs(SERVO_TRAY, deg));
    else strcpy(value, "料盘 --");
    Text(8, 5, value, WHITE);
    snprintf(value, sizeof(value), "在车 %u/3", demo->loaded);
    Text(8, 153, value, GREEN);
    if (stage == DEMO_READY) Text(9, 5, "长按K7下一件  K8停止", GREEN);
    else if (stage == DEMO_FULL) Text(9, 5, "三件完成  K8停止", GREEN);
    else Text(9, 5, "K8 立即停止", AMBER);
}

void Status_Snapshot(bool hostOnline, Command command, uint32_t id, uint8_t loaded,
                     const DisplayContent *content)
{
    static const char *const actions[] = {"待机", "心跳", "急停", "移动", "转向", "取放", "显示"};
    for (unsigned i = 0; i < 10; ++i) screen[i].used = 0;
    calibrationFrame = Calibration_Active() || ArmDemo_Active();
    if (Calibration_Active())
    {
        CalibrationScreen(Calibration_View());
        return;
    }
    if (!ArmDemo_Active())
    {
        Text(0, 5, "上位机", LABEL);
        Text(0, 65, hostOnline ? "在线" : "离线", hostOnline ? GREEN : AMBER);
        Text(0, 125, "任务", LABEL);
        Text(0, 171, actions[command], WHITE);
    }

    HWT101_Sample imu = HWT101_Read(HAL_GetTick());
    DmFeedback dm = DM_Read();
    Angle(5, "航向", imu.yawValid, imu.yawDeg);
    Angle(125, "臂角", dm.angleValid, dm.positionRad * 57.29577951f);
    Motor(1, "左后");
    Motor(2, "右后");
    Motor(3, "左前");
    Motor(4, "右前");
    Motor(ROBOT_X_ID, "X伸缩");
    Motor(ROBOT_Z_ID, "Z升降");
    Joint(dm);

    EncoderRow(7);
    if (ArmDemo_Active())
    {
        DemoStatus();
        return;
    }
    char value[24];
    if (command == CMD_UNKNOWN)
    {
        if (imu.yawValid && imu.biasReady)
        {
            Text(8, 5, "零偏", LABEL);
            unsigned bias = (unsigned)(fabsf(imu.biasDps) * 100.0f + 0.5f);
            snprintf(value, sizeof(value), "%c%u.%02u度/秒",
                     bias && imu.biasDps < 0 ? '-' : '+', bias / 100u, bias % 100);
            Text(8, 49, value, CYAN);
        }
        else
        {
            Text(8, 5, "惯导", LABEL);
            Text(8, 49, imu.yawValid ? "待静置" : "离线", imu.yawValid ? AMBER : RED);
        }
    }
    else
    {
        Text(8, 5, "指令号", LABEL);
        snprintf(value, sizeof(value), "%lu", (unsigned long)id);
        Text(8, 66, value, WHITE);
    }
    Text(8, 159, "在车", LABEL);
    snprintf(value, sizeof(value), "%u/3", (unsigned)loaded);
    Text(8, 207, value, WHITE);

    Text(9, 5, "抓取", LABEL);
    snprintf(value, sizeof(value), "%02u", (unsigned)content->picked);
    Text(9, 42, value, WHITE);
    Text(9, 67, "K8标定", CYAN);
    Text(9, 125, "放置", LABEL);
    snprintf(value, sizeof(value), "%02u", (unsigned)content->placed);
    Text(9, 183, value, WHITE);
}

void Status_RenderLine(unsigned y, uint16_t row[STATUS_SIZE])
{
    unsigned line = y / 24u;
    unsigned height = y % 24u;
    uint16_t bg = Pixel(line % 2 ? STRIPE : PAPER);
    if (height == 23) bg = Pixel(RULE);
    for (unsigned i = 0; i < STATUS_SIZE; ++i) row[i] = bg;
    if (!calibrationFrame && line != 8) row[119] = Pixel(RULE);
    if (height < 4 || height >= 20) return;
    for (unsigned n = 0; n < screen[line].used; ++n)
    {
        const Glyph *glyph = &screen[line].glyphs[n];
        unsigned scan = height - 4u;
        uint16_t bits = glyph->width == 8 ? ((const uint8_t *)glyph->bitmap)[scan]
                                          : ((const uint16_t *)glyph->bitmap)[scan];
        for (unsigned i = 0; i < glyph->width; ++i)
        {
            if (bits & (1u << i)) row[glyph->x + i] = glyph->color;
        }
    }
}
