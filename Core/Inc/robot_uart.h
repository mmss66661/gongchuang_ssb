#ifndef ROBOT_UART_H
#define ROBOT_UART_H

#include <stdint.h>
#include <stdbool.h>

typedef enum { HOST_PORT, IMU_PORT } RobotPort;

void RobotUart_Init(void);
bool RobotUart_Read(RobotPort port, uint8_t *byte);
bool RobotUart_LostData(RobotPort port);
bool RobotUart_Send(const char *line, unsigned length);
void RobotUart_ServiceTx(void);

#endif
