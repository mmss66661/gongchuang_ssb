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
#define ARM_LIFT_DEFAULT  {ROBOT_Z_ID, GEO_Z_MM_PER_REV, NAN, NAN, NAN, 30}
#define ARM_REACH_DEFAULT {ROBOT_X_ID, GEO_X_MM_PER_REV, NAN, NAN, NAN, 30}

/* 实测夹爪朝车右时，车体相对角为 -90°，达妙反馈 +90°。
 * 输出轴直连，逆时针转动时反馈增加。由右侧实测姿态推得车头反馈 +180°。 */
#define ARM_YAW_RATIO        1.0f
#define ARM_YAW_ZERO_DEG     (90.0f + 90.0f * ARM_YAW_RATIO)
#define ARM_YAW_SPEED_DPS    30.0f
#define ARM_LOOK_YAW_SPEED_DPS 75.0f
#define ARM_LOOK_READY_MS    1200u
#define ARM_YAW_TOL_DEG       1.0f

/* Fusion 联调姿态。实际运动目标仍须通过 X/Z 编码器软限位和达妙 PMAX。 */
#define ARM_CLEAR_Z_MM       180.0f
#define ARM_PARK_RADIUS_MM   181.0f
#define ARM_GRIP_OFFSET_MM   GEO_CAD_GRIP_ABOVE_BASE_MM
#define ARM_AXIS_TOL_MM      0.5f
#define ARM_AXIS_ACCELERATION 100u

/* 实测 0x31 机械端点。X 同圈，Z 上升跨过 65535 -> 0 一次。
 * 置 0 时关闭 X/Z 编码器软限位，供自由点动与重测极限使用。 */
#define ARM_ENABLE_SOFT_LIMITS  0
#define ARM_X_RETRACT_PHASE    64201
#define ARM_X_EXTEND_PHASE     46138
#define ARM_Z_BOTTOM_PHASE     31681
#define ARM_Z_TOP_PHASE         7619
/* 两端各留 512 计数，按当前直连几何约 X 0.96 mm、Z 0.63 mm。 */
#define ARM_LIMIT_MARGIN         512

/* 料盘把三个槽转到同一个交接位置。相对云台的 X、Y 和物料底面高度，单位 mm。 */
static const ArmPoint trayPoint = {GEO_CAD_SLOT1_F_MM, GEO_CAD_SLOT1_L_MM, GEO_CAD_SLOT_FLOOR_MM};

/* PB6 按夹爪开度发指令，角度增大时脉宽减小。两端为实测，半开取脉宽中点。 */
#define ARM_GRIP_OPEN_US        1155u
#define ARM_GRIP_PARTIAL_US     1644u
#define ARM_GRIP_CLOSE_US       2133u
#define ARM_GRIP_MAX_DEG         180u
#define ARM_GRIP_HALF_DEG        (ARM_GRIP_MAX_DEG / 2u)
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

/* 示教点使用 0x31 单圈原值与达妙输出轴角度，和毫米坐标参数独立。 */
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
#define ARM_POINT_TOL             64

#endif
