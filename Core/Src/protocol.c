#include "protocol.h"
#include "robot_config.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static const char *const types[] = {
    "", "ping", "stop", "move", "turn", "actuate", "display", "motor", "calx", "deck", "start"
};

const char *Protocol_Event(Command type)
{
    static const char *const kinds[] = {
        "error", "pong", "stop_done", "move_done", "turn_done", "actuate_done", "display_done", "motor_done",
        "calx_done", "deck_done", "start_done"
    };
    return kinds[type];
}

static void Whitespace(char **cursor)
{
    while (**cursor == ' ' || **cursor == '\t' || **cursor == '\r') ++*cursor;
}

static bool Consume(char **cursor, char token)
{
    Whitespace(cursor);
    if (**cursor != token) return false;
    ++*cursor;
    return true;
}

static int Hex4(char **cursor)
{
    int value = 0;
    for (int i = 0; i < 4; ++i)
    {
        char c = **cursor;
        value *= 16;
        if (c >= '0' && c <= '9') value += c - '0';
        else if (c >= 'a' && c <= 'f') value += c - 'a' + 10;
        else if (c >= 'A' && c <= 'F') value += c - 'A' + 10;
        else return -1;
        ++*cursor;
    }
    return value;
}

static bool UnicodeEscape(char **cursor, char **out)
{
    int cp = Hex4(cursor);
    if (cp <= 0 || (cp >= 0xdc00 && cp <= 0xdfff)) return false;
    if (cp >= 0xd800 && cp <= 0xdbff)
    {
        if (strncmp(*cursor, "\\u", 2) != 0) return false;
        *cursor += 2;
        int low = Hex4(cursor);
        if (low < 0xdc00 || low > 0xdfff) return false;
        cp = 0x10000 + (cp - 0xd800) * 1024 + low - 0xdc00;
    }
    if (cp < 128)
    {
        *(*out)++ = (char)cp;
        return true;
    }
    if (cp >= 0x10000) *(*out)++ = (char)(0xf0 | (cp >> 18));
    if (cp >= 0x800)
    {
        int prefix = cp >= 0x10000 ? 0x80 : 0xe0;
        *(*out)++ = (char)(prefix | ((cp >> 12) & 63));
    }
    *(*out)++ = (char)((cp >= 0x800 ? 0x80 : 0xc0) | ((cp >> 6) & 63));
    *(*out)++ = (char)(0x80 | (cp & 63));
    return true;
}

static bool ValidUtf8(const char *text)
{
    const unsigned char *p = (const unsigned char *)text;
    while (*p)
    {
        unsigned char lead = *p++;
        if (lead < 0x80) continue;
        if (lead < 0xc2 || lead > 0xf4) return false;
        /* 排除超长编码、UTF-16 代理区以及大于 U+10FFFF 的码点。 */
        if ((lead == 0xe0 && *p < 0xa0) || (lead == 0xed && *p >= 0xa0) ||
            (lead == 0xf0 && *p < 0x90) || (lead == 0xf4 && *p >= 0x90)) return false;
        unsigned count = lead < 0xe0 ? 1u : (lead < 0xf0 ? 2u : 3u);
        for (unsigned i = 0; i < count; ++i)
        {
            if ((*p++ & 0xc0) != 0x80) return false;
        }
    }
    return true;
}

static char *String(char **cursor)
{
    if (!Consume(cursor, '"')) return NULL;
    char *start = *cursor;
    char *out = start;
    while (**cursor != '"')
    {
        unsigned char c = **cursor;
        if (c < 0x20) return NULL;
        ++*cursor;
        if (c == '\\')
        {
            char escaped = **cursor;
            if (!escaped) return NULL;
            ++*cursor;
            if (escaped == 'u')
            {
                if (!UnicodeEscape(cursor, &out)) return NULL;
                continue;
            }
            const char *codes = "\"\\/bfnrt";
            const char *match = strchr(codes, escaped);
            if (!match) return NULL;
            c = "\"\\/\b\f\n\r\t"[match - codes];
        }
        *out++ = (char)c;
    }
    *out = '\0';
    ++*cursor;
    return ValidUtf8(start) ? start : NULL;
}

static bool Digit(char c)
{
    return c >= '0' && c <= '9';
}

/* 先验证 JSON 数字语法，避免 strtof 接受 nan、十六进制或不完整的指数。 */
static char *NumberEnd(char *p)
{
    if (*p == '-') ++p;
    if (!Digit(*p)) return NULL;
    if (*p == '0') ++p;
    else while (Digit(*p)) ++p;
    if (*p == '.')
    {
        ++p;
        if (!Digit(*p)) return NULL;
        while (Digit(*p)) ++p;
    }
    if (*p == 'e' || *p == 'E')
    {
        ++p;
        if (*p == '+' || *p == '-') ++p;
        if (!Digit(*p)) return NULL;
        while (Digit(*p)) ++p;
    }
    return p;
}

typedef struct
{
    char *string;
    float number;
    uint32_t integer;
    bool isNumber;
    bool isInteger;
    bool present;
} Value;

static bool ReadValue(char **cursor, Value *value)
{
    if (**cursor == '"')
    {
        value->string = String(cursor);
        return value->string != NULL;
    }
    if (!strncmp(*cursor, "true", 4) || !strncmp(*cursor, "null", 4))
    {
        *cursor += 4;
        return true;
    }
    if (!strncmp(*cursor, "false", 5))
    {
        *cursor += 5;
        return true;
    }

    char *start = *cursor;
    char *end = NumberEnd(start);
    if (!end || end - start > 48) return false;
    value->number = strtof(start, cursor);
    if (*cursor != end || !isfinite(value->number)) return false;
    value->isNumber = true;
    value->isInteger = true;
    for (char *p = start; p < end; ++p)
    {
        if (!Digit(*p) || value->integer > (UINT32_MAX - (*p - '0')) / 10u)
        {
            value->isInteger = false;
            break;
        }
        value->integer = value->integer * 10u + (*p - '0');
    }
    return true;
}

enum Field
{
    TYPE, ID, MECH, CODE, X, Y, ANGLE, SPEED, TEXT, PARAMS, ACK_LAST_ID, OP, MM, HEAD, COUNT, PX, PY, PZ, UNKNOWN
};

static enum Field FieldIndex(const char *key, bool nested)
{
    static const char *const keys[] = {
        "t", "id", "mech", "code", "x", "y", "angle", "speed", "text", "params", "ack_last_id", "op", "mm",
        "head", "count", "x", "y", "z"
    };
    for (unsigned i = nested ? PX : TYPE; i < (nested ? UNKNOWN : PX); ++i)
    {
        if (!strcmp(key, keys[i])) return (enum Field)i;
    }
    return UNKNOWN;
}

/* 协议只有顶层对象和一层 params。按字段名解析，不依赖 Python 的键顺序。 */
static bool Object(char **cursor, Value fields[], bool nested)
{
    if (!Consume(cursor, '{')) return false;
    if (Consume(cursor, '}')) return true;
    uint32_t seen = 0;
    do
    {
        char *key = String(cursor);
        if (!key || !Consume(cursor, ':')) return false;
        enum Field field = FieldIndex(key, nested);
        if (field != UNKNOWN)
        {
            uint32_t bit = 1u << field;
            if (seen & bit) return false;
            seen |= bit;
        }
        if (field == PARAMS)
        {
            if (!Object(cursor, fields, true)) return false;
            continue;
        }
        Whitespace(cursor);
        Value value = {.present = true};
        if (!ReadValue(cursor, &value)) return false;
        fields[field] = value;
    } while (Consume(cursor, ','));
    return Consume(cursor, '}');
}

bool Protocol_Parse(char *line, Request *req)
{
    Value f[UNKNOWN + 1] = {0};
    *req = (Request){0};
    if (!Object(&line, f, false)) return false;
    Whitespace(&line);
    if (*line) return false;

    req->hasId = f[ID].isInteger;
    req->id = f[ID].integer;
    if (!f[TYPE].string) return false;
    for (unsigned i = CMD_PING; i <= CMD_START; ++i)
    {
        if (!strcmp(f[TYPE].string, types[i])) req->type = (Command)i;
    }
    if (!req->hasId && req->type != CMD_STOP) return false;
    req->mech = f[MECH].integer;
    switch (req->type)
    {
        case CMD_PING:
            return true;
        case CMD_STOP:
            req->acknowledgeDeck = f[ACK_LAST_ID].present;
            req->validDeckAck = req->hasId && req->mech == ROBOT_OPERATOR_ID && f[ACK_LAST_ID].isInteger;
            req->lastId = f[ACK_LAST_ID].integer;
            return (!f[ID].present || req->hasId) &&
                   (!f[MECH].present || (f[MECH].isInteger &&
                    (req->mech == ROBOT_CHASSIS_ID || req->mech == ROBOT_OPERATOR_ID)));
        case CMD_MOVE:
            req->x = f[X].number;
            req->y = f[Y].number;
            return f[X].isNumber && f[Y].isNumber;
        case CMD_TURN:
            req->angle = f[ANGLE].number;
            req->speed = f[SPEED].number;
            return f[ANGLE].isNumber && f[SPEED].isNumber && req->speed > 0;
        case CMD_ACTUATE:
            req->code = (OperatorCode)f[CODE].integer;
            req->x = f[PX].number;
            req->y = f[PY].number;
            req->z = f[PZ].number;
            if (!f[MECH].isInteger || req->mech != ROBOT_OPERATOR_ID ||
                !f[CODE].isInteger || req->code < OP_FETCH || req->code > OP_PLANE_CLOSE ||
                !f[PX].isNumber || !f[PY].isNumber || !f[PZ].isNumber) return false;
            if (req->code >= OP_PLANE_ALIGN)
                return f[PX].isInteger && f[PX].integer <= UINT16_MAX &&
                       f[PZ].isInteger && f[PZ].integer <= UINT16_MAX;
            return true;
        case CMD_DISPLAY:
            req->text = f[TEXT].string;
            return req->text != NULL;
        case CMD_MOTOR:
            /* 单电机测试：mech=地址 1..6，x=脉冲数，y=方向 0/1，speed=转速 RPM（可选）。 */
            req->x = f[X].number;
            req->y = f[Y].number;
            req->speed = f[SPEED].isNumber ? f[SPEED].number : 30.0f;
            return f[MECH].isInteger && req->mech >= 1u && req->mech <= 6u &&
                   f[X].isInteger && req->x > 0.0f && req->x <= 100000.0f &&
                   f[Y].isNumber && (req->y == 0.0f || req->y == 1.0f) &&
                   req->speed > 0.0f && req->speed <= 100.0f;
        case CMD_CALX:
            /* X 轴两端硬限位标定：op=home_in/home_out/set_in/set_out/status；mm 仅 set_* 必填。 */
            req->op = f[OP].string;
            req->mm = f[MM].number;
            req->hasMm = f[MM].isNumber;
            return f[OP].string != NULL && f[OP].string[0] != '\0' &&
                   (!f[MM].present || f[MM].isNumber);
        case CMD_DECK:
            /* 人工装料登记：mech=5，head 为队首槽位、count 为料盘上的料块数，至少给一个。 */
            req->hasHead = f[HEAD].isInteger;
            req->head = f[HEAD].integer;
            req->hasCount = f[COUNT].isInteger;
            req->count = f[COUNT].integer;
            return f[MECH].isInteger && req->mech == ROBOT_OPERATOR_ID &&
                   (f[HEAD].present || f[COUNT].present) &&
                   (!f[HEAD].present || req->hasHead) && (!f[COUNT].present || req->hasCount);
        case CMD_START:
            if (!f[OP].string) return false;
            if (!strcmp(f[OP].string, "dual")) req->startMode = START_DUAL;
            else if (!strcmp(f[OP].string, "single")) req->startMode = START_SINGLE;
            else if (!strcmp(f[OP].string, "poll")) req->startMode = START_POLL;
            else return false;
            return true;
        default:
            return false;
    }
}
