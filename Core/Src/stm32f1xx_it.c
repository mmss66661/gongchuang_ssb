#include "main.h"
#include "spi.h"
#include "usart.h"

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

void USART3_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart3);
}

void UART4_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart4);
}

void DMA1_Channel3_IRQHandler(void)
{
    HAL_DMA_IRQHandler(hspi1.hdmatx);
}

void DMA2_Channel2_IRQHandler(void)
{
    HAL_DMA_IRQHandler(hspi3.hdmatx);
}
