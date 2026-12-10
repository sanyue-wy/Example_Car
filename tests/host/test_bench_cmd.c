#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "bench_cmd.h"

static BenchCmd parse(const char *s)
{
    BenchCmd cmd;
    uint8_t ok = BenchCmd_Parse(s, (uint16_t)strlen(s), &cmd);
    assert(ok == 1U);
    return cmd;
}

int main(void)
{
    BenchCmd c;

    /* 空行与纯空白不产生动作, 也不算错误 */
    assert(parse("").type == BC_CMD_NONE);
    assert(parse("   \t ").type == BC_CMD_NONE);

    /* 无参数命令, 大小写不敏感, 允许行尾空白 */
    assert(parse("S").type == BC_CMD_STATUS);
    assert(parse("s ").type == BC_CMD_STATUS);
    assert(parse("e").type == BC_CMD_ENCODER);
    assert(parse("X").type == BC_CMD_STOP);
    assert(parse("r").type == BC_CMD_RESET);

    /* 单通道脉冲: 默认值、显式参数、负速度 */
    c = parse("M1");
    assert(c.type == BC_CMD_MOTOR && c.channel == 0U);
    assert(c.duration_ms == BENCH_CMD_DEF_MS);
    assert(c.speed_mmps == BENCH_CMD_DEF_MMPS);

    c = parse("m4 300 -80");
    assert(c.type == BC_CMD_MOTOR && c.channel == 3U);
    assert(c.duration_ms == 300U && c.speed_mmps == -80);

    c = parse("M 2 500");
    assert(c.type == BC_CMD_MOTOR && c.channel == 1U && c.duration_ms == 500U);

    /* 通道/时长/速度越界一律非法 */
    assert(parse("M0").type == BC_CMD_INVALID);
    assert(parse("M5").type == BC_CMD_INVALID);
    assert(parse("M1 0").type == BC_CMD_INVALID);
    assert(parse("M1 1001").type == BC_CMD_INVALID);
    assert(parse("M1 200 0").type == BC_CMD_INVALID);
    assert(parse("M1 200 101").type == BC_CMD_INVALID);
    assert(parse("M1 200 -101").type == BC_CMD_INVALID);
    assert(parse("M1 200 50 extra").type == BC_CMD_INVALID);

    /* 整车定距: 默认值、后退、越界 */
    c = parse("D");
    assert(c.type == BC_CMD_DISTANCE);
    assert(c.distance_mm == BENCH_CMD_DEF_MM);
    assert(c.speed_mmps == BENCH_CMD_DEF_MMPS);

    c = parse("D -50 30");
    assert(c.type == BC_CMD_DISTANCE && c.distance_mm == -50 && c.speed_mmps == 30);

    assert(parse("D 0").type == BC_CMD_INVALID);
    assert(parse("D 301").type == BC_CMD_INVALID);
    assert(parse("D -301").type == BC_CMD_INVALID);
    assert(parse("D 100 0").type == BC_CMD_INVALID);
    assert(parse("D 100 101").type == BC_CMD_INVALID);

    /* 未知命令与非法参数 */
    assert(parse("Z").type == BC_CMD_INVALID);
    assert(parse("STOP").type == BC_CMD_STOP);
    assert(parse(" stop now").type == BC_CMD_INVALID);
    assert(parse("   RuN\t").type == BC_CMD_RUN);
    assert(parse("RUN now").type == BC_CMD_INVALID);
    assert(parse("HELP").type == BC_CMD_HELP);
    assert(parse("servo\tzero").type == BC_CMD_SERVO_ZERO);
    assert(parse("SERVO SWING").type == BC_CMD_SERVO_SWING);
    assert(parse("servo swing extra").type == BC_CMD_INVALID);
    assert(parse("SERVOZERO").type == BC_CMD_INVALID);
    assert(parse("SERVO ZERO extra").type == BC_CMD_INVALID);
    assert(parse("LiFt ZeRo").type == BC_CMD_LIFT_ZERO);
    assert(parse("LIFT TEST").type == BC_CMD_LIFT_TEST);
    assert(parse("LIFT JOG +").type == BC_CMD_LIFT_JOG_UP);
    assert(parse("LIFT JOG - ").type == BC_CMD_LIFT_JOG_DOWN);
    assert(parse("LIFT JOG").type == BC_CMD_INVALID);
    assert(parse("LIFT JOG+").type == BC_CMD_INVALID);
    assert(parse("LIFT JOG +50").type == BC_CMD_INVALID);
    assert(parse("LIFT JOG - 1").type == BC_CMD_INVALID);
    assert(parse("S 1").type == BC_CMD_INVALID);
    assert(parse("M1 abc").type == BC_CMD_INVALID);
    assert(parse("D abc").type == BC_CMD_INVALID);

    /* 空指针不得写入 */
    assert(BenchCmd_Parse(NULL, 0U, &c) == 0U);
    assert(BenchCmd_Parse("S", 1U, NULL) == 0U);

    puts("ALL PASS: bench command parser");
    return 0;
}
