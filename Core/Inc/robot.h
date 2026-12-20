#ifndef ROBOT_H
#define ROBOT_H

/* USART1 PA9/PA10 张大头 1..6，USART2 PA2/PA3 上位机，USART3 PB10/PB11 HWT101。
 * CAN1 PB9(TX)/PB8(RX) 接达妙的 CAN 收发器。
 * 三路均为 115200 8N1。串口初始化完成后调用一次 Robot_Init。 */
void Robot_Init(void);

/* 主循环持续调用，串口收发、心跳、断线保护和机构状态机共用此调度。 */
void Robot_Poll(void);

#endif
