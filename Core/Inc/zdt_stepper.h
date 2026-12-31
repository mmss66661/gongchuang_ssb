#ifndef ZDT_STEPPER_H
#define ZDT_STEPPER_H

#include <stdbool.h>
#include "main.h"

#define ZDT_MOTOR_DIR_CW                0u
#define ZDT_MOTOR_DIR_CCW               1u
#define ZDT_PULSES_PER_REVOLUTION       3200u
#define ZDT_POSITION_COUNTS_PER_REV     65536u
#define ZDT_STATUS_ENABLED             0x01u
#define ZDT_STATUS_AT_TARGET           0x02u
#define ZDT_STATUS_STALL               0x04u  /* 驱动器检测状态，单独出现时不判故障 */
#define ZDT_STATUS_STALL_PROTECTION    0x08u  /* 驱动器已触发堵转保护 */
#define ZDT_MOTOR_COUNT                 6u

typedef struct
{
    bool queried;
    bool online;
    uint8_t flags;
    uint32_t updatedMs;
} ZDT_Feedback;

/* 轮询占用总线期间返回 true，其他请求在下一轮继续。
 * idle 为 true 时允许自动解除驱动器锁存的堵转保护。 */
bool ZDT_MonitorPoll(bool allowCadReference, bool idle);
ZDT_Feedback ZDT_GetFeedback(uint8_t address);

#define ZDT_DBG_CMD_ENABLE              1u
#define ZDT_DBG_CMD_VELOCITY            2u
#define ZDT_DBG_CMD_STOP                3u
#define ZDT_DBG_CMD_RELATIVE            4u
#define ZDT_DBG_CMD_SYNC                5u
#define ZDT_DBG_CMD_READ_FLAGS          6u
#define ZDT_DBG_CMD_READ_POSITION       7u
#define ZDT_DBG_CMD_READ_ENCODER        8u
#define ZDT_DBG_CMD_CLEAR_STALL         9u
#define ZDT_DBG_CMD_READ_CONFIG         10u
#define ZDT_DBG_CMD_WRITE_CONFIG        11u
#define ZDT_DBG_CMD_READ_VOLTAGE        12u

extern volatile uint32_t zdt_dbg_uart_init_status;
extern volatile uint32_t zdt_dbg_enable_status;
extern volatile uint32_t zdt_dbg_velocity_status;
extern volatile uint32_t zdt_dbg_stop_status;
extern volatile uint32_t zdt_dbg_relative_status;
extern volatile uint32_t zdt_dbg_last_hal_status;
extern volatile uint32_t zdt_dbg_last_command;
extern volatile uint32_t zdt_dbg_last_command_ms;
extern volatile uint32_t zdt_dbg_enable_cmd_count;
extern volatile uint32_t zdt_dbg_velocity_cmd_count;
extern volatile uint32_t zdt_dbg_stop_cmd_count;
extern volatile uint32_t zdt_dbg_relative_cmd_count;
extern volatile uint32_t zdt_dbg_uart_tx_count;
extern volatile uint32_t zdt_dbg_uart_tx_error_count;
extern volatile uint8_t zdt_dbg_last_frame[16];
extern volatile uint8_t zdt_dbg_last_frame_length;
extern volatile uint8_t zdt_dbg_last_reply[8];
extern volatile uint32_t zdt_dbg_reply_status;
extern volatile uint8_t zdt_dbg_cfg[4][28];
extern volatile uint8_t zdt_dbg_cfg_status[4];
extern volatile uint8_t zdt_dbg_cfg_write_status;
extern volatile uint16_t zdt_dbg_voltage[4];

HAL_StatusTypeDef ZDT_Stepper_Enable(uint8_t address, bool enabled);
HAL_StatusTypeDef ZDT_Stepper_SetVelocity(uint8_t address,
                                          uint8_t direction,
                                          uint16_t speedRpm,
                                          uint8_t acceleration);
HAL_StatusTypeDef ZDT_Stepper_Stop(uint8_t address);
HAL_StatusTypeDef ZDT_Stepper_MoveRelative(uint8_t address,
                                           uint8_t direction,
                                           uint16_t speedRpm,
                                           uint8_t acceleration,
                                           uint32_t pulses);
HAL_StatusTypeDef ZDT_Stepper_QueueRelative(uint8_t address, uint8_t direction,
                                          uint16_t speedRpm, uint8_t acceleration,
                                          uint32_t pulses, bool fromCurrentPosition);
HAL_StatusTypeDef ZDT_Stepper_StartSynchronized(void);
HAL_StatusTypeDef ZDT_Stepper_ReadFlags(uint8_t address, uint8_t *flags);
HAL_StatusTypeDef ZDT_Stepper_ReadPosition(uint8_t address, int64_t *counts);

/* 主循环专用，单总线只允许一笔在途。HAL_BUSY 时下次用同样参数重入。
 * 回复由 UART4 中断接收。Stop 会取消在途查询。 */
HAL_StatusTypeDef ZDT_PollFlags(uint8_t address, uint8_t *flags);
HAL_StatusTypeDef ZDT_PollReadConfig(uint8_t address, uint8_t config[28]);
HAL_StatusTypeDef ZDT_PollWriteConfig(uint8_t address, const uint8_t config[28], bool save);
HAL_StatusTypeDef ZDT_PollReadVoltage(uint8_t address, uint16_t *mV);
HAL_StatusTypeDef ZDT_PollEnable(uint8_t address);
HAL_StatusTypeDef ZDT_PollEnableState(uint8_t address, bool enabled);
HAL_StatusTypeDef ZDT_PollJog(uint8_t address, uint8_t direction, uint16_t pulses);
HAL_StatusTypeDef ZDT_PollMoveRelative(uint8_t address, uint8_t direction, uint16_t rpm,
                                       uint8_t acceleration, uint32_t pulses);
HAL_StatusTypeDef ZDT_PollClearStall(uint8_t address);
void ZDT_CancelRequest(void);
HAL_StatusTypeDef ZDT_PollPosition(uint8_t address, int64_t *counts);
HAL_StatusTypeDef ZDT_PollEncoder(uint8_t address, uint16_t *phase);
HAL_StatusTypeDef ZDT_PollTarget(uint8_t address, int64_t *counts);
HAL_StatusTypeDef ZDT_PollQueue(uint8_t address, uint8_t direction, uint16_t rpm,
                                uint8_t acceleration, uint32_t pulses);
HAL_StatusTypeDef ZDT_PollSync(void);
HAL_StatusTypeDef ZDT_PollAbsolute(uint8_t address, int32_t pulses, uint16_t rpm,
                                   uint8_t acceleration);
void ZDT_ReceiveError(void);
void ZDT_ReceiveByte(void);

#endif
