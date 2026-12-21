#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* 轮距、轴距均量轮心。减速比为电机转数 / 车轮转数。
 * 0 表示尚未标定，禁止使用未知尺寸换算运动脉冲。 */
#define ROBOT_WHEEL_DIAMETER_MM   76.0f   /* 实车给定，Fusion 的两只占位轮约 60 mm */
#define ROBOT_TRACK_MM            160.0f  /* 实车给定，左右轮中心距 */
#define ROBOT_WHEELBASE_MM        205.0f  /* Fusion 两侧驱动轴线间距 */
#define ROBOT_GEAR_RATIO          1.0f
#define ROBOT_ROLLER_DEG          45.0f
#define ROBOT_STRAFE_GAIN         1.0f    /* 实测补偿，指令距离 / 实际侧移距离 */
#define ROBOT_TURN_GAIN           1.0f    /* 按首段实测角速度/角度校准，默认使用几何值 */
#define ROBOT_DRIVE_MAX_RPM       60.0f
/* 保持转向和普通速度接口的限制。长距离平移单独按上位机时间预算规划。 */
#define ROBOT_TRANSLATE_MAX_RPM   74.0f
#define ROBOT_IMU_SIGN            1.0f   /* 从上向下看，逆时针转动读数应增加 */
#define ROBOT_IMU_STALE_MS        350u
/* 静置时从连续航向帧测量零偏。运动及停车后的振动阶段暂停学习。 */
#define ROBOT_IMU_BIAS_WINDOW_MS  2000u
#define ROBOT_IMU_SETTLE_MS       500u
#define ROBOT_IMU_MAX_BIAS_DPS    1.5f
#define ROBOT_IMU_TRACK_DPS       0.16f
#define ROBOT_TURN_TOL_DEG        1.0f

/* ST7796S 横屏。根据安装朝向及面板极性调整。 */
#define ROBOT_LCD_FLIP_180        0
#define ROBOT_LCD_INVERT          0

/* USART1 的电机地址与上位机的 mech 编号分属两套协议。 */
#define ROBOT_X_ID                5u  /* 齿轮齿条伸缩 */
#define ROBOT_Z_ID                6u  /* 同步带升降 */
/* 待实测行程。旧取料高度与后报的 Z 下限冲突，标定版本上电待机。 */
#ifndef ROBOT_POWERUP_DEMO
#define ROBOT_POWERUP_DEMO        0
#endif
/* 保留已有手动点动的单圈检查，不随是否启动示例而切换。 */
#ifndef ROBOT_JOG_SINGLE_TURN
#define ROBOT_JOG_SINGLE_TURN     1
#endif
#if !((ROBOT_Z_ID == 5 && ROBOT_X_ID == 6) || (ROBOT_Z_ID == 6 && ROBOT_X_ID == 5))
#error "Arm motors must have distinct addresses 5 and 6"
#endif

/* DM-J4310P，经典 CAN 1 Mbit/s。与达妙调试助手中的 ESC_ID、MST_ID 对应。 */
#define ROBOT_DM_ID             0x01u
#define ROBOT_DM_MASTER_ID      0x00u
#define ROBOT_DM_STALE_MS        250u

#define ROBOT_CHASSIS_ID          3u
#define ROBOT_OPERATOR_ID         5u
#define ROBOT_WATCHDOG_MS         1000u
/* 留出停机和回包时间，上位机分别在 8 s / 25 s 超时。 */
#define ROBOT_DRIVE_TIMEOUT_MS    7800u
#define ROBOT_OPERATOR_TIMEOUT_MS 24800u
#define ROBOT_ARM_MOVE_TIMEOUT_MS 4800u  /* 上位机 55 号动作等待 5 秒 */

#endif
