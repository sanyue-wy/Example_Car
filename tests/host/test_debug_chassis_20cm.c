#include <assert.h>
#include <stdint.h>
#include "debug_chassis_20cm.h"

typedef struct {
    uint8_t fresh, estop, motion, starts, holds, start_ok, gate;
    int32_t counters[D20_ENCODER_COUNT];
    int32_t distance;
    float mm, speed;
    uint32_t timeout;
} Mock;

static uint8_t fresh(void *p, uint32_t now) { (void)now; return ((Mock *)p)->fresh; }
static void counters(void *p, int32_t out[D20_ENCODER_COUNT])
{
    Mock *m = (Mock *)p;
    for (uint32_t i = 0U; i < D20_ENCODER_COUNT; ++i) out[i] = m->counters[i];
}
static uint8_t estop(void *p) { return ((Mock *)p)->estop; }
static uint8_t motion(void *p) { return ((Mock *)p)->motion; }
static int32_t dist(void *p) { return ((Mock *)p)->distance; }
static uint8_t start(void *p, float mm, float speed, uint32_t timeout)
{
    Mock *m = (Mock *)p;
    ++m->starts;
    m->mm = mm;
    m->speed = speed;
    m->timeout = timeout;
    return m->start_ok;
}
static void hold(void *p) { ++((Mock *)p)->holds; }
static uint8_t sgate(void *p) { return ((Mock *)p)->gate; }
static Debug20_IO make_io(Mock *m)
{
    Debug20_IO v = { fresh, counters, estop, motion, dist, start, hold, 0, m };
    return v;
}
static void tick(Debug20 *d, Mock *m, uint32_t t)
{
    Debug20_IO v = make_io(m);
    Debug20_Tick(d, t, &v);
}

int main(void)
{
    Debug20 d;
    Mock m = {0};

    /* No valid feedback: bounded initial wait, then HOLD and latch ABORTED. */
    Debug20_Init(&d, 0U);
    tick(&d, &m, 4999U);
    assert(d.state == D20_WAIT_FEEDBACK && m.starts == 0U);
    tick(&d, &m, 5000U);
    assert(d.state == D20_ABORTED && d.failure == D20_FAIL_FEEDBACK_TIMEOUT);

    /* One safe run: feedback -> stable -> countdown -> single 200 mm action -> DONE. */
    m = (Mock){.fresh = 1U, .start_ok = 1U};
    Debug20_Init(&d, 0U);
    tick(&d, &m, 100U);
    tick(&d, &m, 600U);
    assert(d.state == D20_COUNTDOWN);
    tick(&d, &m, 3599U);
    assert(m.starts == 0U);
    tick(&d, &m, 3600U);
    assert(m.starts == 1U && m.mm == 200.0f && m.speed == 60.0f && m.timeout == 8000U);
    /* Opposite-sign wheel counts must still count as progress independently. */
    m.counters[0] = 100;
    m.counters[1] = -100;
    tick(&d, &m, 4000U);
    assert(d.state == D20_RUNNING);
    m.motion = 2U;
    tick(&d, &m, 4001U);
    assert(d.state == D20_DONE && m.holds == 1U);
    tick(&d, &m, 9000U);
    assert(m.starts == 1U); /* No same-boot retry. */

    /* Feedback loss during countdown aborts; it never starts later. */
    m = (Mock){.fresh = 1U, .start_ok = 1U};
    Debug20_Init(&d, 0U);
    tick(&d, &m, 0U);
    tick(&d, &m, 500U);
    tick(&d, &m, 3499U);
    m.fresh = 0U;
    tick(&d, &m, 3500U);
    assert(d.state == D20_ABORTED && d.failure == D20_FAIL_FEEDBACK_STALE && m.starts == 0U);

    /* Stalled counters while CMOTION is RUN abort after 800 ms. */
    m = (Mock){.fresh = 1U, .start_ok = 1U};
    Debug20_Init(&d, 0U);
    tick(&d, &m, 0U);
    tick(&d, &m, 500U);
    tick(&d, &m, 3500U);
    tick(&d, &m, 3501U);
    tick(&d, &m, 4301U);
    assert(d.state == D20_ABORTED && d.failure == D20_FAIL_NO_PROGRESS);

    /* PB12/software emergency latch aborts and holds. */
    m = (Mock){.fresh = 1U, .start_ok = 1U};
    Debug20_Init(&d, 0U);
    tick(&d, &m, 0U);
    tick(&d, &m, 500U);
    tick(&d, &m, 3500U);
    tick(&d, &m, 3501U);
    m.estop = 1U;
    tick(&d, &m, 3502U);
    assert(d.state == D20_ABORTED && d.failure == D20_FAIL_ESTOP);

    /* Unsigned elapsed arithmetic remains correct across HAL tick wrap. */
    m = (Mock){.fresh = 1U, .start_ok = 1U};
    Debug20_Init(&d, 0xFFFFFFF0U);
    tick(&d, &m, 0x00000010U);
    tick(&d, &m, 0x00000204U);
    assert(d.state == D20_COUNTDOWN);

    /* Any non-DONE terminal motion state is a failure. */
    m = (Mock){.fresh = 1U, .start_ok = 1U};
    Debug20_Init(&d, 0U);
    tick(&d, &m, 0U);
    tick(&d, &m, 500U);
    tick(&d, &m, 3500U);
    tick(&d, &m, 3501U);
    m.motion = 3U;
    tick(&d, &m, 3502U);
    assert(d.state == D20_ABORTED && d.failure == D20_FAIL_MOTION_TIMEOUT);

    /* Intermittent fresh frames cannot extend the absolute five-second deadline. */
    m = (Mock){.fresh = 1U, .start_ok = 1U};
    Debug20_Init(&d, 0U);
    tick(&d, &m, 400U); /* STABLE */
    m.fresh = 0U;
    tick(&d, &m, 900U); /* WAIT again */
    m.fresh = 1U;
    tick(&d, &m, 1000U); /* STABLE */
    m.fresh = 0U;
    tick(&d, &m, 1500U); /* WAIT again */
    m.fresh = 1U;
    tick(&d, &m, 2000U); /* STABLE */
    tick(&d, &m, 5000U);
    assert(d.state == D20_ABORTED && d.failure == D20_FAIL_FEEDBACK_TIMEOUT && m.starts == 0U);

    /* Moving totals do not prove forward travel (e.g. spinning in place). */
    m = (Mock){.fresh = 1U, .start_ok = 1U};
    Debug20_Init(&d, 0U);
    tick(&d, &m, 100U); tick(&d, &m, 600U); tick(&d, &m, 3600U);
    for (uint32_t t = 3700U; t <= 4400U; t += 100U) {
        m.counters[0] += 10;
        m.counters[2] -= 10;
        tick(&d, &m, t);
    }
    assert(d.state == D20_ABORTED && d.failure == D20_FAIL_NO_PROGRESS);
    assert(m.holds == 1U && m.starts == 1U);
    tick(&d, &m, 12000U);
    assert(m.starts == 1U);

    /* Reverse travel also cannot refresh the forward-progress deadline. */
    m = (Mock){.fresh = 1U, .start_ok = 1U};
    Debug20_Init(&d, 0U);
    tick(&d, &m, 100U); tick(&d, &m, 600U); tick(&d, &m, 3600U);
    for (uint32_t t = 4000U; t <= 4400U; t += 400U) {
        ++m.counters[0]; m.distance -= 20;
        tick(&d, &m, t);
    }
    assert(d.state == D20_ABORTED && d.failure == D20_FAIL_NO_PROGRESS);

    /* Progress along the requested heading prevents a false 800 ms abort. */
    m = (Mock){.fresh = 1U, .start_ok = 1U};
    Debug20_Init(&d, 0U);
    tick(&d, &m, 100U); tick(&d, &m, 600U); tick(&d, &m, 3600U);
    for (uint32_t t = 4000U; t <= 5200U; t += 400U) {
        ++m.counters[0];
        m.distance += 20;
        tick(&d, &m, t);
        assert(d.state == D20_RUNNING);
    }
    m.motion = 2U; m.distance = 200;
    tick(&d, &m, 5600U);
    assert(d.state == D20_DONE && m.holds == 1U);

    /* Oscillation around an old maximum must not count as new progress. */
    m = (Mock){.fresh = 1U, .start_ok = 1U};
    Debug20_Init(&d, 0U);
    tick(&d, &m, 100U); tick(&d, &m, 600U); tick(&d, &m, 3600U);
    ++m.counters[0]; m.distance = 20;
    tick(&d, &m, 3800U);
    ++m.counters[0]; m.distance = 10;
    tick(&d, &m, 4200U);
    ++m.counters[0]; m.distance = 20;
    tick(&d, &m, 4600U);
    assert(d.state == D20_ABORTED && d.failure == D20_FAIL_NO_PROGRESS);

    /* Distance arithmetic must not overflow for contradictory extreme readings. */
    m = (Mock){.fresh = 1U, .start_ok = 1U};
    Debug20_Init(&d, 0U);
    tick(&d, &m, 100U); tick(&d, &m, 600U); tick(&d, &m, 3600U);
    ++m.counters[0]; m.distance = INT32_MAX;
    tick(&d, &m, 3800U);
    ++m.counters[0]; m.distance = INT32_MIN;
    tick(&d, &m, 4600U);
    assert(d.state == D20_ABORTED && d.failure == D20_FAIL_NO_PROGRESS);

    /* A running backend cannot bypass Debug20's own eight-second bound. */
    m = (Mock){.fresh = 1U, .start_ok = 1U};
    Debug20_Init(&d, 0U);
    tick(&d, &m, 100U); tick(&d, &m, 600U); tick(&d, &m, 3600U);
    ++m.counters[0]; m.distance = 100;
    tick(&d, &m, 11600U);
    assert(d.state == D20_ABORTED && d.failure == D20_FAIL_MOTION_TIMEOUT);
    assert(m.holds == 1U && m.starts == 1U);

    /* A rejected motion start is held and never retried. */
    m = (Mock){.fresh = 1U, .start_ok = 0U};
    Debug20_Init(&d, 0U);
    tick(&d, &m, 0U);
    tick(&d, &m, 500U);
    tick(&d, &m, 3500U);
    assert(d.state == D20_ABORTED && d.failure == D20_FAIL_START && m.starts == 1U && m.holds == 1U);

    /* 串口启动门控: 稳定后停在 ARMED, 不再自动倒计时; 无反馈截止时间不适用于 ARMED. */
    m = (Mock){.fresh = 1U, .start_ok = 1U};
    Debug20_Init(&d, 0U);
    assert(Debug20_SetTarget(&d, 100.0f, 50.0f) == 0U);
    assert((d.target_mm > 99.0f) && (d.target_mm < 101.0f));
    assert((d.speed_mmps > 49.0f) && (d.speed_mmps < 51.0f));
    Debug20_IO gated = make_io(&m);
    gated.start_requested = sgate;
    Debug20_Tick(&d, 100U, &gated);
    Debug20_Tick(&d, 600U, &gated);
    assert(d.state == D20_ARMED && m.starts == 0U);
    Debug20_Tick(&d, 60000U, &gated); /* 远超反馈截止时间, 仍应停在 ARMED */
    assert(d.state == D20_ARMED && m.starts == 0U);

    m.gate = 1U;
    Debug20_Tick(&d, 60100U, &gated);
    assert(d.state == D20_RUNNING && m.starts == 1U);
    assert((m.mm > 99.0f) && (m.mm < 101.0f));
    assert((m.speed > 49.0f) && (m.speed < 51.0f));

    /* ARMED 期间反馈失效必须退回等待, 不能拿旧基准起跑. */
    m = (Mock){.fresh = 1U, .start_ok = 1U};
    Debug20_Init(&d, 0U);
    gated = make_io(&m);
    gated.start_requested = sgate;
    Debug20_Tick(&d, 100U, &gated);
    Debug20_Tick(&d, 600U, &gated);
    assert(d.state == D20_ARMED);
    m.fresh = 0U;
    Debug20_Tick(&d, 700U, &gated);
    assert(d.state == D20_WAIT_FEEDBACK && m.starts == 0U);

    /* 没有 hold 回调就不能起跑: 否则中止/超时只有标志, 没有任何停止输出. */
    m = (Mock){.fresh = 1U, .start_ok = 1U};
    Debug20_Init(&d, 0U);
    {
        Debug20_IO nohold = make_io(&m);
        nohold.hold = 0;
        Debug20_Tick(&d, 100U, &nohold);
        Debug20_Tick(&d, 600U, &nohold);
        Debug20_Tick(&d, 3600U, &nohold);
    }
    assert(d.state == D20_ABORTED && d.failure == D20_FAIL_START);
    assert(m.starts == 0U);

    /* 目标范围护栏: 超限必须被拒绝并保留原值. */
    m = (Mock){0};
    Debug20_Init(&d, 0U);
    assert(Debug20_SetTarget(&d, 301.0f, 50.0f) != 0U);
    assert(Debug20_SetTarget(&d, 100.0f, 101.0f) != 0U);
    assert(Debug20_SetTarget(&d, 100.0f, 9.0f) != 0U);
    assert((d.target_mm > 199.0f) && (d.target_mm < 201.0f));
    return 0;
}
