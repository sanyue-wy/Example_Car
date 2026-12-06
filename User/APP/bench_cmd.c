#include "bench_cmd.h"

/* 字符工具: 解析器不依赖 ctype, 避免 locale/符号裁剪问题 */
static char bc_lower(char c)
{
    return (char)((c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c);
}

static uint8_t bc_is_digit(char c)
{
    return (uint8_t)((c >= '0' && c <= '9') ? 1U : 0U);
}

static void bc_skip_space(const char **p, uint16_t *left)
{
    while ((*left != 0U) && ((**p == ' ') || (**p == '\t')))
    {
        (*p)++;
        (*left)--;
    }
}

/* 读一个可选符号的十进制整数; 成功返回 1 */
static uint8_t bc_read_int(const char **p, uint16_t *left, int32_t *out)
{
    int32_t value = 0;
    uint8_t negative = 0U;
    uint8_t digits = 0U;

    bc_skip_space(p, left);
    if ((*left != 0U) && ((**p == '-') || (**p == '+')))
    {
        negative = (uint8_t)(**p == '-');
        (*p)++;
        (*left)--;
    }
    while ((*left != 0U) && bc_is_digit(**p))
    {
        if (value > (100000L)) { return 0U; }   /* 明显越界, 不必精确累加 */
        value = (value * 10) + (int32_t)(**p - '0');
        digits = 1U;
        (*p)++;
        (*left)--;
    }
    if (digits == 0U) { return 0U; }
    *out = negative ? -value : value;
    return 1U;
}

/* 行尾是否只剩空白 */
static uint8_t bc_tail_blank(const char *p, uint16_t left)
{
    while (left != 0U)
    {
        if ((*p != ' ') && (*p != '\t')) { return 0U; }
        p++;
        left--;
    }
    return 1U;
}

uint8_t BenchCmd_Parse(const char *line, uint16_t len, BenchCmd *out)
{
    const char *p = line;
    uint16_t left = len;
    char head;

    if ((line == 0) || (out == 0)) { return 0U; }

    out->type = BC_CMD_INVALID;
    out->channel = 0U;
    out->speed_mmps = 0;
    out->duration_ms = 0U;
    out->distance_mm = 0;
    out->angle_deg = 0U;

    bc_skip_space(&p, &left);
    if (left == 0U)
    {
        out->type = BC_CMD_NONE;            /* 空行: 无动作, 不算错误 */
        return 1U;
    }

    head = bc_lower(*p);
    p++;
    left--;

    if (head == 's' || head == 'e' || head == 'x' || head == 'r')
    {
        if (!bc_tail_blank(p, left)) { return 1U; }   /* 多余参数 -> INVALID */
        out->type = (head == 's') ? BC_CMD_STATUS :
                    (head == 'e') ? BC_CMD_ENCODER :
                    (head == 'x') ? BC_CMD_STOP : BC_CMD_RESET;
        return 1U;
    }

#if defined(APP_CAR4) && APP_CAR4
    if (head == 'a')
    {
        int32_t angle;

        if (bc_read_int(&p, &left, &angle) && bc_tail_blank(p, left) &&
            (angle >= 0) && (angle <= 270))
        {
            out->type = BC_CMD_SERVO;
            out->angle_deg = (uint16_t)angle;
        }
        return 1U;
    }

    if (head == 'w')
    {
        int32_t mm   = (int32_t)BENCH_CMD_WAVE_MM;
        int32_t mmps = (int32_t)BENCH_CMD_WAVE_MMPS;

        bc_skip_space(&p, &left);
        if (left != 0U)
        {
            if (!bc_read_int(&p, &left, &mm)) { return 1U; }
            bc_skip_space(&p, &left);
            if (left != 0U)
            {
                if (!bc_read_int(&p, &left, &mmps)) { return 1U; }
            }
        }
        if (!bc_tail_blank(p, left)) { return 1U; }
        if (((mm > -BENCH_CMD_DIST_MM_MIN) && (mm < BENCH_CMD_DIST_MM_MIN)) ||
            (mm > BENCH_CMD_DIST_MM_MAX) || (mm < -BENCH_CMD_DIST_MM_MAX))
        {
            return 1U;
        }
        if ((mmps < BENCH_CMD_DIST_MMPS_MIN) || (mmps > BENCH_CMD_MMPS_MAX))
        {
            return 1U;
        }

        out->type = BC_CMD_WAVE;
        out->distance_mm = mm;
        out->speed_mmps = (int16_t)mmps;
        return 1U;
    }
#else
    if (head == 'm')
    {
        int32_t channel;
        int32_t ms = (int32_t)BENCH_CMD_DEF_MS;
        int32_t mmps = (int32_t)BENCH_CMD_DEF_MMPS;

        /* 通道号可紧贴 M, 也可空一格 */
        if (!bc_read_int(&p, &left, &channel)) { return 1U; }
        if ((channel < 1) || (channel > (int32_t)BENCH_CMD_CHANNELS)) { return 1U; }

        bc_skip_space(&p, &left);
        if (left != 0U)
        {
            if (!bc_read_int(&p, &left, &ms)) { return 1U; }
            bc_skip_space(&p, &left);
            if (left != 0U)
            {
                if (!bc_read_int(&p, &left, &mmps)) { return 1U; }
            }
        }
        if (!bc_tail_blank(p, left)) { return 1U; }
        if ((ms < 1) || (ms > (int32_t)BENCH_CMD_MS_MAX)) { return 1U; }
        if ((mmps == 0) ||
            (mmps > (int32_t)BENCH_CMD_MMPS_MAX) ||
            (mmps < -(int32_t)BENCH_CMD_MMPS_MAX)) { return 1U; }

        out->type = BC_CMD_MOTOR;
        out->channel = (uint8_t)(channel - 1);
        out->duration_ms = (uint16_t)ms;
        out->speed_mmps = (int16_t)mmps;
        return 1U;
    }
#endif

    if (head == 'd')
    {
        int32_t mm = (int32_t)BENCH_CMD_DEF_MM;
        int32_t mmps = (int32_t)BENCH_CMD_DEF_MMPS;

        bc_skip_space(&p, &left);
        if (left != 0U)
        {
            if (!bc_read_int(&p, &left, &mm)) { return 1U; }
            bc_skip_space(&p, &left);
            if (left != 0U)
            {
                if (!bc_read_int(&p, &left, &mmps)) { return 1U; }
            }
        }
        if (!bc_tail_blank(p, left)) { return 1U; }
        if (((mm > -BENCH_CMD_DIST_MM_MIN) && (mm < BENCH_CMD_DIST_MM_MIN)) ||
            (mm > BENCH_CMD_DIST_MM_MAX) || (mm < -BENCH_CMD_DIST_MM_MAX)) { return 1U; }
#if defined(APP_CAR4) && APP_CAR4
        if ((mmps < BENCH_CMD_DIST_MMPS_MIN) || (mmps > BENCH_CMD_MMPS_MAX)) { return 1U; }
#else
        if ((mmps == 0) || (mmps > BENCH_CMD_MMPS_MAX) ||
            (mmps < -BENCH_CMD_MMPS_MAX)) { return 1U; }
#endif

        out->type = BC_CMD_DISTANCE;
        out->distance_mm = mm;
        out->speed_mmps = (int16_t)mmps;
        return 1U;
    }

    return 1U;   /* 未知命令 -> INVALID */
}
