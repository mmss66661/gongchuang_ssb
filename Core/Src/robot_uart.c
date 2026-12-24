#include "robot_uart.h"
#include "usart.h"
#include "zdt_stepper.h"
#include <string.h>

#define RX_SIZE 1024u
#define TX_SIZE 4608u

/* 中断只写 head，主循环只写 tail。JSON 行在主循环里单独拼接。 */
typedef struct
{
    uint8_t incoming;
    uint8_t bytes[RX_SIZE];
    volatile uint16_t head, tail;
    volatile bool lost;
} Receiver;

static Receiver rx[2];
static uint8_t tx[TX_SIZE];
static unsigned txRead, txWrite, sending;

static void ArmRx(UART_HandleTypeDef *uart, Receiver *receiver)
{
    if (HAL_UART_Receive_IT(uart, &receiver->incoming, 1u) != HAL_OK)
    {
        receiver->lost = true;
    }
}

void RobotUart_Init(void)
{
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    ArmRx(&huart2, &rx[HOST_PORT]);
    ArmRx(&huart3, &rx[IMU_PORT]);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart->ErrorCode != HAL_UART_ERROR_NONE) return;
    if (uart == &huart4)
    {
        ZDT_ReceiveByte();
        return;
    }
    if (uart != &huart2 && uart != &huart3) return;
    Receiver *receiver = &rx[uart == &huart2 ? HOST_PORT : IMU_PORT];
    uint16_t next = (receiver->head + 1u) % RX_SIZE;
    if (next == receiver->tail)
    {
        receiver->lost = true;
    }
    else
    {
        receiver->bytes[receiver->head] = receiver->incoming;
        __DMB();
        receiver->head = next;
    }
    ArmRx(uart, receiver);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart4)
    {
        ZDT_ReceiveError();
        return;
    }
    if (uart != &huart2 && uart != &huart3) return;
    Receiver *receiver = &rx[uart == &huart2 ? HOST_PORT : IMU_PORT];
    receiver->lost = true;
    if (uart->RxState == HAL_UART_STATE_READY) ArmRx(uart, receiver);
}

bool RobotUart_LostData(RobotPort port)
{
    Receiver *receiver = &rx[port];
    if (!receiver->lost) return false;
    receiver->lost = false;
    receiver->tail = receiver->head;
    UART_HandleTypeDef *uart = port == HOST_PORT ? &huart2 : &huart3;
    if (uart->RxState == HAL_UART_STATE_READY) ArmRx(uart, receiver);
    return true;
}

bool RobotUart_Read(RobotPort port, uint8_t *byte)
{
    Receiver *receiver = &rx[port];
    if (receiver->lost || receiver->head == receiver->tail) return false;
    __DMB();
    *byte = receiver->bytes[receiver->tail];
    receiver->tail = (receiver->tail + 1u) % RX_SIZE;
    return true;
}

/* 发送缓冲区在中断完成前由 HAL 持有，所有队列操作都在主循环中进行。 */
void RobotUart_ServiceTx(void)
{
    if (huart2.gState != HAL_UART_STATE_READY) return;
    txRead = (txRead + sending) % TX_SIZE;
    sending = 0;
    if (txRead == txWrite) return;

    unsigned length = txWrite > txRead ? txWrite - txRead : TX_SIZE - txRead;
    if (HAL_UART_Transmit_IT(&huart2, &tx[txRead], length) == HAL_OK)
    {
        sending = length;
    }
}

bool RobotUart_Send(const char *line, unsigned length)
{
    RobotUart_ServiceTx();
    unsigned freeBytes = (txRead + TX_SIZE - txWrite - 1u) % TX_SIZE;
    if (length > freeBytes) return false;
    unsigned first = TX_SIZE - txWrite;
    if (first > length) first = length;
    memcpy(&tx[txWrite], line, first);
    memcpy(tx, line + first, length - first);
    txWrite = (txWrite + length) % TX_SIZE;
    RobotUart_ServiceTx();
    return true;
}
