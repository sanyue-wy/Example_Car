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

#if defined(APP_CAR4) && APP_CAR4
    assert(parse("M1").type == BC_CMD_INVALID);
    c = parse(" a 135 ");
    assert(c.type == BC_CMD_SERVO && c.angle_deg == 135U);
    assert(parse("A 0").type == BC_CMD_SERVO);
    c = parse("A 270");
    assert(c.type == BC_CMD_SERVO && c.angle_deg == 270U);
    assert(parse("A").type == BC_CMD_INVALID);
    assert(parse("A -1").type == BC_CMD_INVALID);
    assert(parse("A 271").type == BC_CMD_INVALID);
    assert(parse("A 90 2").type == BC_CMD_INVALID);

    /* W: 边走边摆, 默认 200mm / 100mm/s */
    c = parse("W");
    assert(c.type == BC_CMD_WAVE);
    assert(c.distance_mm == BENCH_CMD_WAVE_MM);
    assert(c.speed_mmps == BENCH_CMD_WAVE_MMPS);
    c = parse("w 150 60");
    assert(c.type == BC_CMD_WAVE && c.distance_mm == 150 && c.speed_mmps == 60);
    c = parse("W -200 50");
    assert(c.type == BC_CMD_WAVE && c.distance_mm == -200);
    assert(parse("W 9").type == BC_CMD_INVALID);
    assert(parse("W 1001").type == BC_CMD_INVALID);
    assert(parse("W 200 29").type == BC_CMD_INVALID);
    assert(parse("W 200 101").type == BC_CMD_INVALID);
    assert(parse("W 200 50 1").type == BC_CMD_INVALID);
#else
    assert(parse("A 135").type == BC_CMD_INVALID);
    assert(parse("W").type == BC_CMD_INVALID);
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
#endif

    /* 整车定距: 默认值、后退、越界 */
    c = parse("D");
    assert(c.type == BC_CMD_DISTANCE);
    assert(c.distance_mm == BENCH_CMD_DEF_MM);
    assert(c.speed_mmps == BENCH_CMD_DEF_MMPS);

    c = parse("D -50 30");
    assert(c.type == BC_CMD_DISTANCE && c.distance_mm == -50 && c.speed_mmps == 30);

    assert(parse("D 0").type == BC_CMD_INVALID);
#if defined(APP_CAR4) && APP_CAR4
    c = parse("D 1000 100");
    assert(c.type == BC_CMD_DISTANCE && c.distance_mm == 1000 && c.speed_mmps == 100);
    assert(parse("D -1000").type == BC_CMD_DISTANCE);
    assert(parse("D 1001").type == BC_CMD_INVALID);
    assert(parse("D -1001").type == BC_CMD_INVALID);
    assert(parse("D 9").type == BC_CMD_INVALID);
    assert(parse("D 10").type == BC_CMD_DISTANCE);
    assert(parse("D 200 29").type == BC_CMD_INVALID);
    assert(parse("D 200 -50").type == BC_CMD_INVALID);
#else
    assert(parse("D 301").type == BC_CMD_INVALID);
    assert(parse("D -301").type == BC_CMD_INVALID);
#endif
    assert(parse("D 100 0").type == BC_CMD_INVALID);
    assert(parse("D 100 101").type == BC_CMD_INVALID);

    /* 未知命令与非法参数 */
    assert(parse("Z").type == BC_CMD_INVALID);
    assert(parse("STOP").type == BC_CMD_INVALID);
    assert(parse("S 1").type == BC_CMD_INVALID);
    assert(parse("M1 abc").type == BC_CMD_INVALID);
    assert(parse("D abc").type == BC_CMD_INVALID);

    /* 空指针不得写入 */
    assert(BenchCmd_Parse(NULL, 0U, &c) == 0U);
    assert(BenchCmd_Parse("S", 1U, NULL) == 0U);

    puts("ALL PASS: bench command parser");
    return 0;
}
