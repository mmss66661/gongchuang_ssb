#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define PROTOCOL_LINE_MAX 8192u

typedef enum
{
    CMD_UNKNOWN, CMD_PING, CMD_STOP, CMD_MOVE, CMD_TURN, CMD_ACTUATE, CMD_DISPLAY
} Command;

typedef enum
{
    OP_FETCH = 51, OP_PLACE = 52, OP_RETRIEVE = 53, OP_STACK = 54, OP_MOVE = 55
} OperatorCode;

typedef struct
{
    Command type;
    uint32_t id;
    bool hasId;
    uint32_t mech;             /* stop 省略 mech 时为 0，表示全车 */
    OperatorCode code;
    float x, y, z;             /* m：51~54 为底面高度，55 为末端高度，(0,0,0.25) 保留给拍照位 */
    float angle, speed;        /* 度，度/秒 */
    const char *text;          /* 指向原行内解码的 UTF-8，下一行开始时失效 */
} Request;

/* 原地解析一个以 NUL 结尾的 JSON 行。失败时仍可用 hasId 回送请求级错误。 */
bool Protocol_Parse(char *line, Request *request);
const char *Protocol_Event(Command type);

#endif
