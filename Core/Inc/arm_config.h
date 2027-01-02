#ifndef ARM_CONFIG_H
#define ARM_CONFIG_H

#include <math.h>
#include <stdint.h>
#include "robot_config.h"
#include "mechanism_geometry.h"

/* NAN 表示未实测。所有机械参数的长度单位为 mm，角度为 °。
 * 以云台为原点，车头为 +X、车左为 +Y。Z 与上位机共用高度基准。
 * X 的 minMm、maxMm 为实测回转半径，zeroMm 为沿齿条投影的原点坐标。
 * Z 的三个量均为高度。均与只读单圈编码显示无关。
 * mmPerRev 为有符号行程：电机位置读数增加一圈时，伸出/升高为正。 */
typedef struct
{
    uint8_t address;
    float mmPerRev;
    float zeroMm;
    float minMm;
    float maxMm;
    uint16_t rpm;
} ArmAxis;

typedef struct
{
    float xMm, yMm, baseZmm;
} ArmPoint;

/* 按键标定和正常取放共用同一份轴参数。 */
extern ArmAxis lift, reach;
#define ARM_LIFT_DEFAULT  {ROBOT_Z_ID, GEO_Z_MM_PER_REV, NAN, NAN, NAN, 120}
#define ARM_REACH_DEFAULT {ROBOT_X_ID, GEO_X_MM_PER_REV, NAN, NAN, NAN, 120}

/* 实测 look 位达妙反馈 +90° 时机械臂朝车右（云台系 -90°，相机在云台右侧约 0.142 m）。
 * 三环标定（60°~120° 五姿态相机轨迹拟合，残差 1.1 mm）得相机方向 = 反馈角 - 175.2°，
 * 再扣相机/夹爪侧偏 4.1° 得机架朝向 = 反馈角 - 179.3°；旧示教“夹爪朝车右时反馈 +90°”
 * 亦对应零角 180°。输出轴直连，逆时针转动时反馈增加，故车头 0° 对应反馈约 179.1°。
 * 2026-12-31 按实车放料位置再整体 +1.5°，取 180.6°。 */
#define ARM_YAW_RATIO        1.0f
#define ARM_YAW_ZERO_DEG     180.6f
/* 2027-01-02 达妙速度从 150°/s 降到 120°/s，减小到位时的过冲/振荡。 */
#define ARM_YAW_SPEED_DPS    120.0f
#define ARM_LOOK_YAW_SPEED_DPS 120.0f
#define ARM_LOOK_READY_MS    1200u
#define ARM_YAW_TOL_DEG       1.0f

/* 达妙反馈角（模 360°）的元件区禁入扇区：310°~360° 与 0°~15°。
 * 该扇区是车上放元件的一侧，目标角与转动路径都必须避开，只允许在 (15°,310°)
 * 内选择等效角；跨禁区时改从另一侧绕行。 */
#define ARM_YAW_SAFE_MIN_DEG   15.0f
#define ARM_YAW_SAFE_MAX_DEG   310.0f

/* 避障回转高度：2026-12-26 实测 Z 高度 158 mm 能稳定到位，160 mm 会触发
 * z_not_stationary 并偶发 6 号驱动器掉线清基准；软上限收到 157.5 mm（展开 137819），
 * 避障高度收到 156.0 mm（展开 136592，比放料位 128121 高约 10.3 mm），
 * 仍高于料盘放料位和环上 60 mm 物料。 */
#define ARM_Z_BOTTOM_PHASE     31500
#define ARM_X_RETRACT_PHASE    46907
#define ARM_X_EXTEND_PHASE     27955
/* 展开多圈坐标（1 圈 = 65536 计数）。
 * Z: 31500 -> 65535 -> 0 -> 65535 -> 6747 (实际可用上限 137819 ≈ 高度 157.5 mm)
 * X: 46907 -> 0 -> 65535 -> 27955              (行程  84488 计数 ≈ 157.95 mm) */
#define ARM_ENABLE_SOFT_LIMITS  1
#define ARM_Z_MIN_POS          31500
#define ARM_Z_MAX_POS          (65536 * 2 + 6747)                /* 137819 ≈ 157.5 mm */
/* Z 顶圈相位阈值：与 ARM_Z_MAX_POS 的顶圈上限一致（137819 - 2*65536）。
 * 若取值大于顶圈上限，中间圈 78~80 mm 高度段的相位会没有合法圈次，
 * 抬升途中会被误判为 axis_out_of_range。 */
#define ARM_Z_TOP_PHASE         (ARM_Z_MAX_POS - 65536 * 2)
#define ARM_Z_CLEAR_POS        (65536 * 2 + 5520)                /* 136592 ≈ 156.0 mm */
#define ARM_X_MIN_POS          ARM_X_EXTEND_PHASE                /*  27955 */
#define ARM_X_MAX_POS          (65536 + ARM_X_RETRACT_PHASE)     /* 112443 */
/* X 内端硬限位对应的逻辑展开坐标（旧齿轮安装时内端相位 48253 对齐得到）。
 * 齿轮重装只改变 0x31 的绝对相位，不改物理限位；X 回零时用当前内端计数
 * 直接对齐到这里，并记录新的相位偏移，保证 look 位等逻辑坐标不变。 */
#define ARM_X_LIMIT_INNER_POS  113789
#define ARM_X_HARD_MARGIN      4096
/* 两端各留 512 计数，按当前直连几何约 X 0.96 mm、Z 0.63 mm。 */
#define ARM_LIMIT_MARGIN         512
/* 上电停靠校验：Z 轴断电后会落到机械底限位，实测展开位置约 29545，
 * 比 ARM_Z_MIN_POS 低约 1955 计数（≈2.39 mm）。只在核对当前停靠位置时
 * 允许这段余量，运动目标仍按 ARM_LIMIT_MARGIN 限制。 */
#define ARM_Z_PARK_MARGIN       2560

/* 实测三槽共用放料/归位点：X=38057（初始段）、Z=62585（中间段）、达妙=-118.2°。
 * 实测地面 60 mm 物料抓持点：Z=33375（第一段）。 */
#define ARM_GROUND_Z_PHASE      33375
#define ARM_GROUND_Z_POS        ARM_GROUND_Z_PHASE               /*  33375 */
#define ARM_TRAY_DROP_X_PHASE   38057
#define ARM_TRAY_DROP_Z_PHASE   62585
#define ARM_DROP_X_POS          (65536 + ARM_TRAY_DROP_X_PHASE)  /* 103593 */
#define ARM_DROP_Z_POS          (65536 + ARM_TRAY_DROP_Z_PHASE)  /* 128121 */
#define ARM_TRAY_DROP_YAW_DEG   (-118.2f)
#define ARM_TRAY_BASE_Z_MM      115.66f  /* (128121 - 33375) * 80 / 65536 */

/* 固定拍照位：X=44626（第一段）、Z=33899（第二段，展开 99435）、达妙=+90°。
 * 原 Z=58475（高度 60.64 mm）时停车半径 0.19 m 下三环 0.30 m 跨度顶满画面、
 * 外环被裁切；抬到 110.66 mm（+50 mm）后相机离环面约 0.286 m，三环完整入画。
 * 达妙反馈角是原始反馈角，PrepareObservation 直接使用，不经过 ARM_YAW_ZERO_DEG。 */
#define ARM_LOOK_X_PHASE        44626
#define ARM_LOOK_Z_PHASE        33899
#define ARM_LOOK_X_POS          (65536 + ARM_LOOK_X_PHASE)       /* 110162 */
#define ARM_LOOK_Z_POS          (65536 + ARM_LOOK_Z_PHASE)       /*  99435 */
#define ARM_LOOK_YAW_DEG        90.0f

/* 避障高度与收臂半径。156.0 mm 对应展开 136592，比放料位高约 10.3 mm；
 * 原 159.0 mm 已贴近 Z 轴实际最高点（约 158~159 mm），抬升时会到不了位或掉驱动器基准。 */
#define ARM_CLEAR_Z_MM       156.0f
#define ARM_PARK_RADIUS_MM   181.0f
#define ARM_GRIP_OFFSET_MM   GEO_CAD_GRIP_ABOVE_BASE_MM
#define ARM_AXIS_TOL_MM      0.5f
#define ARM_AXIS_ACCELERATION 100u

/* 料盘把三个槽转到同一个交接位置。相对云台的 X、Y 和物料底面高度（相对地面抓持点），单位 mm。
 * 2026-12-31 重新手动示教实测：X=60.82、Y=138.28，夹持中心高 138.78 mm（底面 108.78 mm），
 * 达妙反馈 241.36°（机体 62.26°）；零角 +1.5° 后目标反馈 242.86°。
 * 2027-01-02 放置位整体 +2°（曾再 +1° 到 +3°，实测偏 1° 后回退）：保持半径 151.06 mm
 * 和高度不变，绕云台逆时针转 2°，得 X=55.953、Y=140.318，达妙目标反馈 244.86°。
 * 上方 ARM_TRAY_* 仍是上电 CAD 基准锚点，不随示教点改动。 */
static const ArmPoint trayPoint = {55.953f, 140.318f, 108.783f};

/* PB6 按夹爪开度发指令，角度增大时脉宽减小。两端为实测，半开取脉宽中点。
 * 实测张开位为 180°（1155 us）；look 位需要再张开 15° 让开相机视野，
 * 上限放宽到 195°（按同一斜率约 1073 us），180° 及以下的标定脉宽不变。
 * 实测机械闭合位约 15°（2051 us）；0°（2133 us）会继续顶住止挡，舵机持续出力。 */
#define ARM_GRIP_OPEN_US        1155u
#define ARM_GRIP_PARTIAL_US     1644u
#define ARM_GRIP_CLOSE_US       2133u
#define ARM_GRIP_HALF_DEG        90u
#define ARM_GRIP_MAX_DEG        195u
#define ARM_GRIP_CLOSE_DEG       15u
#if ARM_GRIP_OPEN_US >= ARM_GRIP_PARTIAL_US || ARM_GRIP_PARTIAL_US >= ARM_GRIP_CLOSE_US
#error "Gripper pulse widths must increase from open to closed"
#endif

/* PB7 轮趣 S20F 定位版。下列三个角度按原有整数换算分别输出 2500/1640/774 us。 */
#define ARM_TRAY_MAX_DEG         270u
#define ARM_TRAY_MIN_US          500u
#define ARM_TRAY_MAX_US         2500u
#define ARM_TRAY_FIRST_DEG       270u
#define ARM_TRAY_SECOND_DEG      154u
#define ARM_TRAY_THIRD_DEG        37u
#define ARM_GRIP_WAIT_MS         450u
#define ARM_TRAY_WAIT_MS        1400u

/* 旧示教点保留供离线仿真回放核对历史记录；实车多圈基准使用上方 ARM_DROP_*_POS。 */
#define ARM_HOME_Z               36145
#define ARM_HOME_X               57923
#define ARM_HOME_YAW_DEG        (-180.0f)
#define ARM_PICK_Z                6577
#define ARM_PICK_X               44805
#define ARM_PICK_YAW_DEG        (-236.6f)
#define ARM_DROP_Z               ARM_HOME_Z
#define ARM_DROP_X               ARM_HOME_X
#define ARM_DROP_YAW_DEG        (-117.6f)
#define ARM_CARRY_Z              64000
typedef struct
{
    uint16_t x, z;
    float yawDeg;
} CameraPose;
/* 到位/复核计数容差：约 X 0.24 mm、Z 0.16 mm。原 64 计数（Z 0.08 mm）
 * 因 0x36 与 0x31 的配对量化误差，偶尔在 Z 目标差 70 计数时报 look_not_reached。 */
#define ARM_POINT_TOL             64
/* look 位最终复核容差单独放宽：0x36/0x31 配对存在少量量化误差，
 * Z 实测差 70 余计数（约 0.09 mm）时原 64 计数会偶发 look_not_reached。 */
#define ARM_LOOK_TOL              160

#endif
