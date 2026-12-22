#ifndef MECHANISM_GEOMETRY_H
#define MECHANISM_GEOMETRY_H

/* Fusion《整车》静态几何，长度 mm、角度 deg。这里不定义机械限位。
 * 驱动器分辨率与上位机坐标约定分别在 zdt_stepper.h、kinematics.h。 */
#define GEO_PI                    3.14159265358979323846f
#define GEO_X_MODULE_MM           1.5f
#define GEO_X_TEETH               26u
#define GEO_Z_PITCH_MM            5.0f
#define GEO_Z_TEETH               16u
/* 直连，X 伸出时计数降低，Z 上升时计数增加。两点实测可覆盖此比例。 */
#define GEO_X_MM_PER_REV          (-GEO_PI * GEO_X_MODULE_MM * GEO_X_TEETH)
#define GEO_Z_MM_PER_REV          (GEO_Z_PITCH_MM * GEO_Z_TEETH)
#define GEO_TIP_SIDE_MM           10.55f /* 面向夹爪，垂直于齿条、向左为正 */

/* CAD 平面基底为沿车长朝模型 +Z 一侧、向左，竖直朝 +Y。
 * 实车若以前后相反的方向为车头，平面内两分量均取负。 */
#define GEO_PIVOT_F_MM            (-6.5f)    /* 两轮轴中点 -> 云台 */
#define GEO_PIVOT_L_MM            (-50.0f)
#define GEO_TRAY_F_MM             (-10.0f)   /* 云台 -> 料盘中心 */
#define GEO_TRAY_L_MM             139.5f
#define GEO_TRAY_RADIUS_MM        52.0f
#define GEO_TRAY_SLOT_DEG         120.0f

/* 离线装配以 CAD 最外侧杯位为第一槽，对应旧示教的首槽交接。
 * 底面高包含料盘安装耳上移 8 mm 和四轮落地修正 4.81 mm。 */
#define GEO_CAD_SLOT1_F_MM        (-2.4632f)
#define GEO_CAD_SLOT1_L_MM        190.92175f
#define GEO_CAD_SLOT_FLOOR_MM     (94.3213f + 8.0f + 4.81f)
#define GEO_CAD_GRIP_ABOVE_BASE_MM 30.0f   /* 60 mm 初赛物料的中部夹持假设 */

/* 夹爪两侧末级齿轮中心距，及 CAD 当前姿态内弧两端圆心中点相对同侧齿轴的分量。 */
#define GEO_JAW_PIVOT_MM          27.0f
#define GEO_JAW_OUT_MM            35.01216f
#define GEO_JAW_UP_MM             (-51.08550f)
#define GEO_JAW_ARC_RADIUS_MM     15.0f

#endif
