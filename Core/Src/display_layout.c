#include "display_layout.h"
#include <string.h>

/* STM32 小端存储，DMA 按字节发送，高字节在前。 */
#define LCD_COLOR(rgb565) ((uint16_t)(((rgb565) << 8) | ((rgb565) >> 8)))
#define WHITE LCD_COLOR(0xffff)
#define AQUA  LCD_COLOR(0x47da)
#define GOLD  LCD_COLOR(0xfe47)
#define RULE  LCD_COLOR(0x22cb)

/* 每个字 16×16，左侧像素对应最高位。 */
static const uint16_t labels[4][16] = {
    {   /* 抓 */
        0x2004, 0x2038, 0x23c0, 0xfd28, 0x2128, 0x2128, 0x2528, 0x3928,
        0xe124, 0x2124, 0x2124, 0x2224, 0x2222, 0x2422, 0x2421, 0x4821
    },
    {   /* 取 */
        0x0000, 0xff00, 0x42fe, 0x4242, 0x7e42, 0x4244, 0x4224, 0x7e24,
        0x4228, 0x4218, 0x4710, 0x7a28, 0xc224, 0x0244, 0x0282, 0x0301
    },
    {   /* 放 */
        0x1020, 0x0820, 0x0020, 0xff40, 0x207f, 0x2084, 0x20c4, 0x3e44,
        0x2248, 0x2228, 0x4230, 0x4210, 0x4228, 0x8444, 0x9c82, 0x0101
    },
    {   /* 置 */
        0x7ffe, 0x4422, 0x4422, 0x7ffe, 0x0100, 0xffff, 0x0100, 0x3ffc,
        0x2004, 0x3ffc, 0x2004, 0x3ffc, 0x2004, 0x3ffc, 0x2004, 0xffff
    }
};

static void Span(uint16_t *pixels, unsigned count, uint16_t color)
{
    for (unsigned i = 0; i < count; ++i) pixels[i] = color;
}

/* 七段数字高 80 px，按 55.68 mm / 320 px 换算约 13.9 mm。 */
static void Digit(uint16_t *dst, unsigned y, unsigned digit, unsigned width)
{
    /* 从顶段起顺时针，最后一位为中段。 */
    static const uint8_t segments[] = {
        0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x6f
    };
    uint8_t bits = segments[digit];
    unsigned stroke = width < 36 ? 6u : 9u;
    if (digit == 1)
    {
        Span(dst + (width - stroke) / 2, stroke, WHITE);
        return;
    }
    unsigned half = stroke / 2;
    if ((y < stroke && (bits & 0x01)) ||
        (y >= 40 - half && y < 40 + half && (bits & 0x40)) ||
        (y >= 80 - stroke && (bits & 0x08)))
    {
        Span(dst + 1, width - 2, WHITE);
    }
    if (y < 2 || y >= 78) return;
    if (bits & (y < 40 ? 0x20 : 0x10)) Span(dst, stroke, WHITE);
    if (bits & (y < 40 ? 0x02 : 0x04)) Span(dst + width - stroke, stroke, WHITE);
}

static void TaskLine(const char *text, unsigned y, uint16_t *row)
{
    unsigned length = strlen(text);
    unsigned x = (LCD_WIDTH - length * 32u) / 2u;
    for (unsigned i = 0; i < length; ++i, x += 32)
    {
        char c = text[i];
        if (c >= '0' && c <= '9')
        {
            Digit(row + x + 3, y, c - '0', 26);
        }
        else
        {
            if (y >= 37 && y < 43) Span(row + x + 4, 24, GOLD);
            if (c == '+' && y >= 27 && y < 53) Span(row + x + 13, 6, GOLD);
        }
    }
}

static void CountLine(unsigned y, uint16_t count, unsigned label, uint16_t color, uint16_t *row)
{
    for (unsigned i = 0; i < 2; ++i)
    {
        uint16_t mask = labels[label + i][y / 5];
        for (unsigned bit = 0; bit < 16; ++bit)
        {
            if (mask & (0x8000u >> bit))
            {
                Span(row + 26 + 92 * i + 5 * bit, 5, color);
            }
        }
    }
    /* 赛程通常为两位数，台架连续运行时也能显示 uint16_t 的完整范围。 */
    unsigned step = count < 1000 ? 60u : 46u;
    for (unsigned i = 0; i < 2 || count; ++i)
    {
        Digit(row + 461 - (i + 1) * step, y, count % 10u, step - 10);
        count /= 10u;
    }
}

void Display_RenderLine(const DisplayContent *content, unsigned y, uint16_t row[LCD_WIDTH])
{
    memset(row, 0, LCD_WIDTH * sizeof(*row));
    if (y >= 14 && y < 94) TaskLine(content->task, y - 14, row);
    else if (y >= 121 && y < 201) CountLine(y - 121, content->picked, 0, AQUA, row);
    else if (y >= 227 && y < 307) CountLine(y - 227, content->placed, 2, GOLD, row);
    else if (y == 106 || y == 107 || y == 213 || y == 214) Span(row + 12, 456, RULE);
}
