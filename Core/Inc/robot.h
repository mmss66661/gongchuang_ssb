#ifndef ROBOT_H
#define ROBOT_H

#include <stdint.h>

/* UART4 PC10/PC11 张大头 1..6，USART2 PA2/PA3 上位机，USART3 PB10/PB11 HWT101。
 * CAN1 PD1(TX)/PD0(RX) 接达妙的 CAN 收发器。
 * 三路均为 115200 8N1。串口初始化完成后调用一次 Robot_Init。 */
void Robot_Init(void);

/* 主循环持续调用，串口收发、心跳、断线保护和机构状态机共用此调度。 */
void Robot_Poll(void);

/* 待发按键状态：mode 0=未启用 1=双键 2=单键 3=急停锁定。 */
void Robot_StartFeedback(uint8_t *mode, uint8_t *zone, uint8_t *selected);

#endif
