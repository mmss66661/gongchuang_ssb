#ifndef DISPLAY_LAYOUT_H
#define DISPLAY_LAYOUT_H

#include <stdint.h>
#include "protocol.h"

#define LCD_WIDTH 480u
#define LCD_HEIGHT 320u
#define TASK_CODE_LENGTH 15u
#define STATUS_SIZE 240u

typedef struct
{
    char task[TASK_CODE_LENGTH + 1];
    uint16_t picked;
    uint16_t placed;
} DisplayContent;

/* 写入一行 RGB565 像素，字节顺序为 SPI 发送顺序。 */
void Display_RenderLine(const DisplayContent *content, unsigned y, uint16_t row[LCD_WIDTH]);
void Status_Snapshot(bool hostOnline, Command command, uint32_t id, uint8_t loaded,
                     const DisplayContent *content);
void Status_RenderLine(unsigned y, uint16_t row[STATUS_SIZE]);

#endif
