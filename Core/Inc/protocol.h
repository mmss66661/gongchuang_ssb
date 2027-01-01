#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define PROTOCOL_LINE_MAX 8192u

typedef enum
{
    CMD_UNKNOWN, CMD_PING, CMD_STOP, CMD_MOVE, CMD_TURN, CMD_ACTUATE, CMD_DISPLAY, CMD_MOTOR, CMD_CALX,
    CMD_DECK, CMD_START
} Command;

typedef enum
{
    START_DUAL, START_SINGLE, START_POLL
} StartMode;

typedef enum
{
    OP_FETCH = 51, OP_PLACE = 52, OP_RETRIEVE = 53, OP_STACK = 54, OP_MOVE = 55,
    OP_PLANE_ALIGN = 56, OP_PLANE_OPEN = 57, OP_PLANE_CLOSE = 58
} OperatorCode;

typedef struct
{
    Command type;
    uint32_t id;
    bool hasId;
    bool acknowledgeDeck, validDeckAck;
    uint32_t lastId;
    uint32_t mech;             /* stop 省略 mech 时为 0，表示全车 */
    OperatorCode code;
    float x, y, z;             /* 51~55 用米，56~57 用 X 单圈、达妙角度、Z 锁定单圈 */
    float angle, speed;        /* 度，度/秒 */
    const char *text;          /* 指向原行内解码的 UTF-8，下一行开始时失效 */
    const char *op;            /* calx 子命令：home_in / home_out / set_in / set_out / status */
    float mm;                  /* calx set_in / set_out 的夹持点回转半径（毫米） */
    bool hasMm;
    uint32_t head, count;      /* deck 人工装料登记：料盘队首槽位与料块数，均可省略 */
    bool hasHead, hasCount;
    StartMode startMode;       /* start 的子命令：dual / single / poll */
} Request;

/* 原地解析一个以 NUL 结尾的 JSON 行。失败时仍可用 hasId 回送请求级错误。 */
bool Protocol_Parse(char *line, Request *request);
const char *Protocol_Event(Command type);

#endif
