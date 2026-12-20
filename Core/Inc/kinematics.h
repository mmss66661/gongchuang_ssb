#ifndef KINEMATICS_H
#define KINEMATICS_H

#include <stdbool.h>
#include <stdint.h>
#include "mechanism_geometry.h"

/* 无 HAL 依赖。车体系 +X 向前、+Y 向左、+Z 向上，逆时针转角为正。
 * Wheel 的下标与 ID-1 对应；正值始终是该轮使车辆前进的方向。 */
typedef enum { LEFT_REAR, RIGHT_REAR, LEFT_FRONT, RIGHT_FRONT, WHEEL_COUNT } Wheel;
typedef struct { float forwardMm, leftMm, yawDeg; } BodyMotion;
typedef struct { float xMm, yMm, zMm; } KinPoint;
typedef struct { float extensionMm, heightMm, yawDeg; } KinJoints;
typedef struct { float mmPerRev, interceptMm; } KinScale;

/* 输入可用一次位移或每秒速度，输出分别为轮缘 mm 或 mm/s。 */
bool Kin_WheelTravel(BodyMotion body, float wheelMm[WHEEL_COUNT]);
bool Kin_BodyMotion(const float wheelMm[WHEEL_COUNT], BodyMotion *body);
float Kin_MotorRevPerMm(void);
bool Kin_WheelRpm(BodyMotion speed, float rpm[WHEEL_COUNT], float *scale);
bool Kin_FromCounts(const int64_t counts[WHEEL_COUNT], uint32_t countsPerRev, BodyMotion *body);
/* 恒定车体系速度下的平面位姿积分，world 为车体中心在场地坐标系的位姿。 */
bool Kin_Integrate(BodyMotion *world, BodyMotion local);
/* 平面刚体坐标变换。frame 为子坐标系原点与朝向在父系中的位姿。 */
bool Kin_ToParent(BodyMotion frame, KinPoint local, KinPoint *parent);
bool Kin_ToLocal(BodyMotion frame, KinPoint parent, KinPoint *local);

/* 电机计数为有符号连续值。单圈传感器跨圈时应显式提供圈次。 */
bool Kin_FitScale(int64_t a, float mmA, int64_t b, float mmB, uint32_t cpr, KinScale *out);
float Kin_AxisMm(KinScale axis, int64_t counts, uint32_t cpr);
float Kin_AxisCounts(KinScale axis, float mm, uint32_t cpr);
/* 过 65535 -> 0 记 +1，反向过界记 -1。单圈数值本身不提供圈次。 */
int64_t Kin_PhaseDelta(uint16_t start, uint16_t end, int32_t wraps);
float Kin_Projection(float radiusMm, float sideMm);
bool Kin_ArmForward(KinJoints q, float sideMm, float gripOffsetMm, KinPoint *xyz);
bool Kin_ArmInverse(KinPoint xyz, float sideMm, float gripOffsetMm, KinJoints *q);
/* 选取限位内离参考角最近的同向等效角，不把过界目标强制截断。 */
bool Kin_AngleBranch(float angle, float previous, float lo, float hi, float *chosen);
bool Kin_TraySlot(KinPoint center, float radiusMm, float firstDeg,
                  float rotationDeg, int order, unsigned slot, KinPoint *location);
bool Kin_TrayRotation(KinPoint center, KinPoint target, float radiusMm, float tolMm,
                      float firstDeg, int order, unsigned slot, float *rotationDeg);
/* 被动机构：两轮接地点的高度差；两个爪指内弧基准中心的间距和高度。 */
float Kin_RockerHeight(float trackMm, float rollDeg);
bool Kin_JawReference(float outwardDeg, float *spacingMm, float *heightMm);
bool Kin_JawAngle(float spacingMm, float referenceDeg, float *outwardDeg);

#endif
