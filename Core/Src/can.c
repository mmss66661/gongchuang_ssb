#include "can.h"

CAN_HandleTypeDef hcan1;

void MX_CAN1_Init(void)
{
    hcan1.Instance = CAN1;
    hcan1.Init.Prescaler = 3;
    hcan1.Init.Mode = CAN_MODE_NORMAL;
    hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
#if defined(STM32F103xE)
    hcan1.Init.TimeSeg1 = CAN_BS1_9TQ;   /* 36 MHz / 3 / 12 = 1 Mbit/s */
#else
    hcan1.Init.TimeSeg1 = CAN_BS1_11TQ;  /* 42 MHz / 3 / 14 = 1 Mbit/s */
#endif
    hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
    hcan1.Init.AutoBusOff = ENABLE;
    hcan1.Init.AutoRetransmission = ENABLE;
    hcan1.Init.TransmitFifoPriority = DISABLE;
    if (HAL_CAN_Init(&hcan1) != HAL_OK) Error_Handler();
}

void HAL_CAN_MspInit(CAN_HandleTypeDef *can)
{
    if (can->Instance != CAN1) return;
    __HAL_RCC_CAN1_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {0};
#if defined(STM32F103xE)
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_AFIO_REMAP_CAN1_3(); /* CAN_RX=PD0, CAN_TX=PD1 */
    __HAL_AFIO_REMAP_SWJ_NOJTAG(); /* 保留 SWD，释放 PB3 给小屏 */
    gpio.Pin = GPIO_PIN_0;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOD, &gpio);
    gpio.Pin = GPIO_PIN_1;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOD, &gpio);
#else
    __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOB, &gpio);
#endif
}
