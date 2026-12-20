#include "robot_devices.h"
#include "display_layout.h"
#include "robot_config.h"
#include "arm_calibration.h"
#include "spi.h"
#include <string.h>

typedef enum
{
    RESET_LOW, RESET_RECOVERY, SLEEP_OUT, PANEL_READY, IDLE, SENDING, FAULT
} DisplayState;

typedef struct
{
    SPI_HandleTypeDef *spi;
    GPIO_TypeDef *csPort, *dcPort;
    uint16_t cs, dc;
    uint16_t width, height;
    uint16_t *row;
    unsigned rowIndex;
    DisplayState state;
    uint32_t startedMs;
    bool dirty, panelOn;
} Panel;

/* 每个屏独占一个 DMA 行缓冲，均位于普通 SRAM。 */
static uint16_t taskRow[LCD_WIDTH], statusRow[STATUS_SIZE];
static Panel taskPanel = {
    .spi = &hspi1, .csPort = GPIOA, .cs = GPIO_PIN_4, .dcPort = GPIOB, .dc = GPIO_PIN_1,
    .width = LCD_WIDTH, .height = LCD_HEIGHT, .row = taskRow
};
static Panel statusPanel = {
    .spi = &hspi3, .csPort = GPIOD, .cs = GPIO_PIN_11, .dcPort = GPIOD, .dc = GPIO_PIN_12,
    .width = STATUS_SIZE, .height = STATUS_SIZE, .row = statusRow
};
static DisplayContent requested = { .task = "---+---+---+---" };
static DisplayContent drawing;
static uint32_t lastStatusMs;

static void ResetPanel(Panel *panel)
{
    HAL_GPIO_WritePin(panel->csPort, panel->cs, GPIO_PIN_SET);
    HAL_GPIO_WritePin(panel->dcPort, panel->dc, GPIO_PIN_SET);
    if (panel == &taskPanel) HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
    else HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_RESET);
    panel->state = RESET_LOW;
    panel->startedMs = HAL_GetTick();
    panel->dirty = true;
    panel->panelOn = false;
}

void Display_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    ResetPanel(&taskPanel);
    ResetPanel(&statusPanel);
    GPIO_InitTypeDef gpio = {0};
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pin = GPIO_PIN_4;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    HAL_GPIO_Init(GPIOB, &gpio);
    gpio.Pin = GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13;
    HAL_GPIO_Init(GPIOD, &gpio);
}

void Display_SetCounts(uint16_t picked, uint16_t placed)
{
    if (requested.picked == picked && requested.placed == placed) return;
    requested.picked = picked;
    requested.placed = placed;
    taskPanel.dirty = true;
}

HAL_StatusTypeDef Display_Write(const char *text, uint16_t picked, uint16_t placed)
{
    if (!text || !*text) return HAL_ERROR;
    size_t length = strlen(text);
    if (length > TASK_CODE_LENGTH || strspn(text, "0123456789+-") != length) return HAL_ERROR;
    if (taskPanel.state == FAULT) ResetPanel(&taskPanel);
    if (strcmp(requested.task, text) != 0)
    {
        memcpy(requested.task, text, length + 1u);
        taskPanel.dirty = true;
    }
    Display_SetCounts(picked, placed);
    return HAL_OK;
}

static bool CommandWrite(Panel *p, uint8_t command, const uint8_t *data, unsigned count)
{
    HAL_GPIO_WritePin(p->csPort, p->cs, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(p->dcPort, p->dc, GPIO_PIN_RESET);
    if (HAL_SPI_Transmit(p->spi, &command, 1, 3) != HAL_OK) return false;
    HAL_GPIO_WritePin(p->dcPort, p->dc, GPIO_PIN_SET);
    if (count && HAL_SPI_Transmit(p->spi, data, count, 3) != HAL_OK) return false;
    /* RAMWR 到最后一行发送完成之间，保持片选有效。 */
    if (command != 0x2c) HAL_GPIO_WritePin(p->csPort, p->cs, GPIO_PIN_SET);
    return true;
}

typedef struct
{
    uint8_t command, length, data[14];
} InitCommand;

static bool ConfigurePanel(Panel *p)
{
    static const InitCommand st7796[] = {
        {0xf0, 1, {0xc3}}, {0xf0, 1, {0x96}},
        {0x36, 1, {ROBOT_LCD_FLIP_180 ? 0xe8 : 0x28}},
        {0x3a, 1, {0x55}},
        {0xb4, 1, {0x01}},
        {0xb6, 3, {0x80, 0x02, 0x3b}},
        {0xe8, 8, {0x40, 0x8a, 0x00, 0x00, 0x29, 0x19, 0xa5, 0x33}},
        {0xc1, 1, {0x06}}, {0xc2, 1, {0xa7}}, {0xc5, 1, {0x18}},
        {0xf0, 1, {0x3c}}, {0xf0, 1, {0x69}},
        {ROBOT_LCD_INVERT ? 0x21 : 0x20, 0, {0}}
    };
    /* 鹿小班 LXB407ZG-P1 的 lcd_spi_154.c 所用 ST7789 面板参数。 */
    static const InitCommand st7789[] = {
        {0x36, 1, {0x00}}, {0x3a, 1, {0x05}},
        {0xb2, 5, {0x0c, 0x0c, 0x00, 0x33, 0x33}},
        {0xb7, 1, {0x35}}, {0xbb, 1, {0x19}}, {0xc0, 1, {0x2c}},
        {0xc2, 1, {0x01}}, {0xc3, 1, {0x12}}, {0xc4, 1, {0x20}},
        {0xc6, 1, {0x0f}}, {0xd0, 2, {0xa4, 0xa1}},
        {0xe0, 14, {0xd0, 0x04, 0x0d, 0x11, 0x13, 0x2b, 0x3f, 0x54, 0x4c, 0x18, 0x0d, 0x0b, 0x1f, 0x23}},
        {0xe1, 14, {0xd0, 0x04, 0x0c, 0x11, 0x13, 0x2c, 0x3f, 0x44, 0x51, 0x2f, 0x1f, 0x1f, 0x20, 0x23}},
        {0x21, 0, {0}}
    };
    const InitCommand *table = p == &taskPanel ? st7796 : st7789;
    unsigned count = p == &taskPanel ? sizeof(st7796) / sizeof(*table) : sizeof(st7789) / sizeof(*table);
    for (unsigned i = 0; i < count; ++i)
    {
        if (!CommandWrite(p, table[i].command, table[i].data, table[i].length)) return false;
    }
    return true;
}

static bool StartFrame(Panel *p)
{
    uint8_t columns[] = {0, 0, (p->width - 1) >> 8, (p->width - 1) & 255};
    uint8_t rows[] = {0, 0, (p->height - 1) >> 8, (p->height - 1) & 255};
    if (p == &taskPanel) drawing = requested;
    p->dirty = false;
    p->rowIndex = 0;
    return CommandWrite(p, 0x2a, columns, sizeof(columns)) &&
           CommandWrite(p, 0x2b, rows, sizeof(rows)) &&
           CommandWrite(p, 0x2c, NULL, 0);
}

static HAL_StatusTypeDef TransferFailed(Panel *p)
{
    HAL_SPI_Abort(p->spi);
    HAL_GPIO_WritePin(p->csPort, p->cs, GPIO_PIN_SET);
    p->state = FAULT;
    p->startedMs = HAL_GetTick();
    return HAL_ERROR;
}

static HAL_StatusTypeDef SendLine(Panel *p)
{
    if (p == &taskPanel) Display_RenderLine(&drawing, p->rowIndex, p->row);
    else Status_RenderLine(p->rowIndex, p->row);
    if (HAL_SPI_Transmit_DMA(p->spi, (const uint8_t *)p->row, p->width * 2u) != HAL_OK)
    {
        return TransferFailed(p);
    }
    p->startedMs = HAL_GetTick();
    p->state = SENDING;
    return HAL_BUSY;
}

/* 两个屏幕分别调度，任一屏幕等待 DMA 时允许另一个屏幕继续。 */
static HAL_StatusTypeDef PollPanel(Panel *p)
{
    uint32_t elapsed = HAL_GetTick() - p->startedMs;
    switch (p->state)
    {
        case RESET_LOW:
            if (elapsed < 20u) return HAL_BUSY;
            if (p == &taskPanel) HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
            else if (!CommandWrite(p, 0x01, NULL, 0)) return TransferFailed(p);
            p->state = RESET_RECOVERY;
            break;
        case RESET_RECOVERY:
            if (elapsed < 120u) return HAL_BUSY;
            if (!CommandWrite(p, 0x11, NULL, 0)) return TransferFailed(p);
            p->state = SLEEP_OUT;
            break;
        case SLEEP_OUT:
            if (elapsed < 120u) return HAL_BUSY;
            if (!ConfigurePanel(p)) return TransferFailed(p);
            p->state = PANEL_READY;
            break;
        case PANEL_READY:
            if (elapsed < 120u) return HAL_BUSY;
            p->state = IDLE;
            break;
        case IDLE:
            if (!p->dirty) return HAL_OK;
            if (!StartFrame(p)) return TransferFailed(p);
            return SendLine(p);
        case SENDING:
            if (HAL_SPI_GetError(p->spi) != HAL_SPI_ERROR_NONE) return TransferFailed(p);
            if (HAL_SPI_GetState(p->spi) != HAL_SPI_STATE_READY)
            {
                if (elapsed >= 20u) return TransferFailed(p);
                return HAL_BUSY;
            }
            if (++p->rowIndex < p->height) return SendLine(p);
            HAL_GPIO_WritePin(p->csPort, p->cs, GPIO_PIN_SET);
            if (!p->panelOn)
            {
                if (!CommandWrite(p, 0x29, NULL, 0)) return TransferFailed(p);
                if (p == &statusPanel) HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_SET);
                p->panelOn = true;
            }
            p->state = IDLE;
            return p->dirty ? HAL_BUSY : HAL_OK;
        case FAULT:
        default:
            return HAL_ERROR;
    }
    p->startedMs = HAL_GetTick();
    return HAL_BUSY;
}

HAL_StatusTypeDef Display_Poll(void)
{
    return PollPanel(&taskPanel);
}

void StatusDisplay_Poll(bool hostOnline, Command command, uint32_t id, uint8_t loaded)
{
    uint32_t now = HAL_GetTick();
    if (statusPanel.state == FAULT && now - statusPanel.startedMs >= 1000u)
    {
        ResetPanel(&statusPanel);
    }
    uint32_t refreshMs = Calibration_Active() ? 80u : 150u;
    if (statusPanel.state == IDLE && (statusPanel.dirty || now - lastStatusMs >= refreshMs))
    {
        Status_Snapshot(hostOnline, command, id, loaded, &requested);
        lastStatusMs = now;
        statusPanel.dirty = true;
    }
    PollPanel(&statusPanel);
}
