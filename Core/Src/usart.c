#include "usart.h"
#include "zdt_stepper.h"

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
UART_HandleTypeDef huart4;

static void InitPort(UART_HandleTypeDef *uart, USART_TypeDef *instance, uint32_t baud)
{
    uart->Instance = instance;
    uart->Init.BaudRate = baud;
    uart->Init.WordLength = UART_WORDLENGTH_8B;
    uart->Init.StopBits = UART_STOPBITS_1;
    uart->Init.Parity = UART_PARITY_NONE;
    uart->Init.Mode = UART_MODE_TX_RX;
    uart->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    uart->Init.OverSampling = UART_OVERSAMPLING_16;

    HAL_StatusTypeDef status = HAL_UART_Init(uart);
    if (instance == UART4)
    {
        zdt_dbg_uart_init_status = status;
    }
    if (status != HAL_OK)
    {
        Error_Handler();
    }
}

void MX_UART4_Init(void)
{
    InitPort(&huart4, UART4, 115200u);   /* PC10/PC11: ZDT */
}

void MX_USART2_UART_Init(void)
{
    InitPort(&huart2, USART2, 115200u);  /* PA2/PA3: host */
}

void MX_USART3_UART_Init(void)
{
    InitPort(&huart3, USART3, 115200u);  /* PB10/PB11: HWT101 */
}

void HAL_UART_MspInit(UART_HandleTypeDef *handle)
{
    GPIO_TypeDef *port;
    uint16_t tx, rx;
    IRQn_Type irq;
    if (handle->Instance == UART4)
    {
        __HAL_RCC_UART4_CLK_ENABLE();
        __HAL_RCC_GPIOC_CLK_ENABLE();
        port = GPIOC;
        tx = GPIO_PIN_10;
        rx = GPIO_PIN_11;
        irq = UART4_IRQn;
    }
    else if (handle->Instance == USART2)
    {
        __HAL_RCC_USART2_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        port = GPIOA;
        tx = GPIO_PIN_2;
        rx = GPIO_PIN_3;
        irq = USART2_IRQn;
    }
    else if (handle->Instance == USART3)
    {
        __HAL_RCC_USART3_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();
        port = GPIOB;
        tx = GPIO_PIN_10;
        rx = GPIO_PIN_11;
        irq = USART3_IRQn;
    }
    else
    {
        return;
    }
    GPIO_InitTypeDef gpio = {0};
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
#if defined(STM32F103xE)
    gpio.Pin = tx;
    HAL_GPIO_Init(port, &gpio);
    gpio.Pin = rx;
    gpio.Mode = GPIO_MODE_INPUT;
#else
    gpio.Pin = tx | rx;
    /* F407 上 USART2/3 使用 AF7，UART4 使用 AF8。 */
    gpio.Alternate = handle->Instance == UART4 ? GPIO_AF8_UART4 : GPIO_AF7_USART1;
#endif
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(port, &gpio);
    HAL_NVIC_SetPriority(irq, handle->Instance == USART2 ? 1u : 2u, 0u);
    HAL_NVIC_EnableIRQ(irq);
}
