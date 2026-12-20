#include "spi.h"

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi3;
static DMA_HandleTypeDef dma1Tx, dma3Tx;

static void InitPort(SPI_HandleTypeDef *spi, SPI_TypeDef *instance, uint32_t divider)
{
    spi->Instance = instance;
    spi->Init.Mode = SPI_MODE_MASTER;
    spi->Init.Direction = SPI_DIRECTION_1LINE;
    spi->Init.DataSize = SPI_DATASIZE_8BIT;
    spi->Init.CLKPolarity = SPI_POLARITY_LOW;
    spi->Init.CLKPhase = SPI_PHASE_1EDGE;
    spi->Init.NSS = SPI_NSS_SOFT;
    spi->Init.BaudRatePrescaler = divider;
    spi->Init.FirstBit = SPI_FIRSTBIT_MSB;
    spi->Init.TIMode = SPI_TIMODE_DISABLE;
    spi->Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    spi->Init.CRCPolynomial = 7;
    if (HAL_SPI_Init(spi) != HAL_OK) Error_Handler();
}

void MX_SPI1_Init(void)
{
    /* ST7796S: F103 9 MHz，F407 10.5 MHz */
    InitPort(&hspi1, SPI1, SPI_BAUDRATEPRESCALER_8);
}

void MX_SPI3_Init(void)
{
    /* 鹿小班 ST7789: F103 18 MHz，F407 21 MHz */
    InitPort(&hspi3, SPI3, SPI_BAUDRATEPRESCALER_2);
}

void HAL_SPI_MspInit(SPI_HandleTypeDef *spi)
{
    GPIO_InitTypeDef gpio = {0};
    DMA_HandleTypeDef *dma;
    IRQn_Type irq;
    gpio.Mode = GPIO_MODE_AF_PP;
#if defined(STM32F103xE)
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
#else
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
#endif
    gpio.Pull = GPIO_NOPULL;
    if (spi->Instance == SPI1)
    {
        __HAL_RCC_GPIOA_CLK_ENABLE();
        __HAL_RCC_SPI1_CLK_ENABLE();
        gpio.Pin = GPIO_PIN_5 | GPIO_PIN_7;
        dma = &dma1Tx;
#if defined(STM32F103xE)
        __HAL_RCC_DMA1_CLK_ENABLE();
        dma->Instance = DMA1_Channel3;
        irq = DMA1_Channel3_IRQn;
#else
        __HAL_RCC_DMA2_CLK_ENABLE();
        gpio.Alternate = GPIO_AF5_SPI1;
        dma->Instance = DMA2_Stream3;
        dma->Init.Channel = DMA_CHANNEL_3;
        irq = DMA2_Stream3_IRQn;
#endif
        HAL_GPIO_Init(GPIOA, &gpio);
    }
    else if (spi->Instance == SPI3)
    {
        __HAL_RCC_GPIOB_CLK_ENABLE();
        __HAL_RCC_SPI3_CLK_ENABLE();
        gpio.Pin = GPIO_PIN_3 | GPIO_PIN_5;
        dma = &dma3Tx;
#if defined(STM32F103xE)
        __HAL_RCC_DMA2_CLK_ENABLE();
        dma->Instance = DMA2_Channel2;
        irq = DMA2_Channel2_IRQn;
#else
        __HAL_RCC_DMA1_CLK_ENABLE();
        gpio.Alternate = GPIO_AF6_SPI3;
        dma->Instance = DMA1_Stream7;
        dma->Init.Channel = DMA_CHANNEL_0;
        irq = DMA1_Stream7_IRQn;
#endif
        HAL_GPIO_Init(GPIOB, &gpio);
    }
    else
    {
        return;
    }

    dma->Init.Direction = DMA_MEMORY_TO_PERIPH;
    dma->Init.PeriphInc = DMA_PINC_DISABLE;
    dma->Init.MemInc = DMA_MINC_ENABLE;
    dma->Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    dma->Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    dma->Init.Mode = DMA_NORMAL;
    dma->Init.Priority = DMA_PRIORITY_LOW;
#if !defined(STM32F103xE)
    dma->Init.FIFOMode = DMA_FIFOMODE_DISABLE;
#endif
    if (HAL_DMA_Init(dma) != HAL_OK) Error_Handler();
    __HAL_LINKDMA(spi, hdmatx, *dma);
    HAL_NVIC_SetPriority(irq, 4, 0);
    HAL_NVIC_EnableIRQ(irq);
}
