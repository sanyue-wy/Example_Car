#include <assert.h>
#include <stdint.h>
#include "debug_wheel_probe.h"

typedef struct {
    uint8_t  fresh;
    uint8_t  abort;
    uint8_t  busy;
    int32_t  counts[WPROBE_CHANNELS];
    int16_t  pwm[WPROBE_CHANNELS];
    int8_t   sign[WPROBE_CHANNELS];  /* +1: counts follow pwm, -1: opposite, 0: no motion */
    int      coast_calls;
    int      coast_busy;
    int      set_calls;
} Mock;

static uint8_t fresh(void *p, uint32_t now) { (void)now; return ((Mock *)p)->fresh; }
static void counts(void *p, int32_t out[WPROBE_CHANNELS])
{
    Mock *m = (Mock *)p;
    for (uint32_t i = 0U; i < WPROBE_CHANNELS; ++i) { out[i] = m->counts[i]; }
}
static uint8_t abort_req(void *p) { return ((Mock *)p)->abort; }
static uint8_t set_pwm(void *p, uint8_t ch, int16_t pwm)
{
    Mock *m = (Mock *)p;
    m->set_calls++;
    if (m->busy) { return 1U; }
    m->pwm[ch] = pwm;
    return 0U;
}
static uint8_t coast(void *p)
{
    Mock *m = (Mock *)p;
    m->coast_calls++;
    if (m->coast_busy) { return 1U; }
    for (uint32_t i = 0U; i < WPROBE_CHANNELS; ++i) { m->pwm[i] = 0; }
    return 0U;
}

static WProbe_IO make_io(Mock *m)
{
    WProbe_IO io = { fresh, counts, abort_req, set_pwm, coast, m };
    return io;
}

/* 每 10ms 模拟一次轮子响应: 只有当前被 PWM 驱动的通道会动 */
static void step(Mock *m, WProbe *p, uint32_t t)
{
    for (uint32_t i = 0U; i < WPROBE_CHANNELS; ++i)
    {
        if (m->pwm[i] != 0)
        {
            m->counts[i] += (int32_t)m->sign[i] * ((m->pwm[i] > 0) ? 20 : -20);
        }
    }
    WProbe_IO io = make_io(m);
    WProbe_Tick(p, t, &io);
}

static void run_until_done(Mock *m, WProbe *p, uint32_t *t, uint32_t limit_ms)
{
    uint32_t start = *t;
    while ((p->state != WPROBE_DONE) && (p->state != WPROBE_ABORTED) &&
           ((*t - start) < limit_ms))
    {
        *t += 10U;
        step(m, p, *t);
    }
}

int main(void)
{
    WProbe p;
    Mock m;
    uint32_t t = 0U;

    /* 全部通道相序一致: 正 PWM 计数增大, 负 PWM 计数减小. */
    m = (Mock){ .fresh = 1U, .sign = { 1, 1, 1, 1 } };
    WProbe_Init(&p, 0U);
    run_until_done(&m, &p, &t, 60000U);
    assert(p.state == WPROBE_DONE);
    for (uint8_t ch = 0U; ch < WPROBE_CHANNELS; ++ch)
    {
        assert(p.pwm_pos[ch] != 0);
        assert(p.pwm_neg[ch] < 0);
        assert(p.delta_pos[ch] > 0);
        assert(p.delta_neg[ch] < 0);
        assert(WProbe_EncoderMatchesPwm(&p, ch) == 1U);
    }
    assert(m.coast_calls > 0);
    /* 主循环可能远快于串口: 发送必须限频, 不能每拍一帧把 UART 打满. */
    assert(m.set_calls < 400);

    /* 终态仍要周期补发零输出, 且不应再下发非零 PWM. */
    {
        int coast_before = m.coast_calls;
        for (uint32_t i = 0U; i < 200U; ++i) { step(&m, &p, t + 10U + i * 10U); }
        assert(m.coast_calls > coast_before);
        for (uint8_t ch = 0U; ch < WPROBE_CHANNELS; ++ch) { assert(m.pwm[ch] == 0); }
    }

    /* 某通道 A/B 相序反了: 正 PWM 计数反而减小. */
    t = 0U;
    m = (Mock){ .fresh = 1U, .sign = { 1, 1, -1, 1 } };
    WProbe_Init(&p, 0U);
    run_until_done(&m, &p, &t, 60000U);
    assert(p.state == WPROBE_DONE);
    assert(WProbe_EncoderMatchesPwm(&p, 0U) == 1U);
    assert(WProbe_EncoderMatchesPwm(&p, 2U) == 0U);
    assert(p.pwm_pos[2] > 0 && p.pwm_neg[2] < 0);
    assert(p.delta_pos[2] < 0 && p.delta_neg[2] > 0);

    /* 电机/编码器完全没反应: 不能给相序结论. */
    t = 0U;
    m = (Mock){ .fresh = 1U, .sign = { 0, 0, 0, 0 } };
    WProbe_Init(&p, 0U);
    run_until_done(&m, &p, &t, 60000U);
    assert(p.state == WPROBE_DONE);
    for (uint8_t ch = 0U; ch < WPROBE_CHANNELS; ++ch)
    {
        assert(p.pwm_pos[ch] == 0 && p.pwm_neg[ch] == 0);
        assert(WProbe_EncoderMatchesPwm(&p, ch) == 0xFFU);
    }

    /* 没有反馈: 有界失败并进入终态, 绝不下发动作. */
    t = 0U;
    m = (Mock){ .fresh = 0U, .sign = { 1, 1, 1, 1 } };
    WProbe_Init(&p, 0U);
    run_until_done(&m, &p, &t, 10000U);
    assert(p.state == WPROBE_ABORTED);
    assert(p.event & WPROBE_EV_FEEDBACK_TIMEOUT);
    for (uint8_t ch = 0U; ch < WPROBE_CHANNELS; ++ch) { assert(m.pwm[ch] == 0); }

    /* 运行中急停: 立即进入终态并持续 coast. */
    t = 0U;
    m = (Mock){ .fresh = 1U, .sign = { 1, 1, 1, 1 } };
    WProbe_Init(&p, 0U);
    for (uint32_t i = 0U; i < 600U; ++i) { t += 10U; step(&m, &p, t); }
    assert(p.state == WPROBE_STEP);
    m.abort = 1U;
    t += 10U;
    step(&m, &p, t);
    assert(p.state == WPROBE_ABORTED);
    assert(p.event & WPROBE_EV_ABORTED);

    /* UART 忙时不能跳到下一级, 也不能判"没动". */
    t = 0U;
    m = (Mock){ .fresh = 1U, .sign = { 1, 1, 1, 1 }, .busy = 1U };
    WProbe_Init(&p, 0U);
    for (uint32_t i = 0U; i < 3000U; ++i) { t += 10U; step(&m, &p, t); }
    assert(p.state == WPROBE_STEP);
    assert(p.level_idx == 0U);

    /* coast 一直忙: 必须留在 STOP 重试, 不许带着残余动作开下一个方向. */
    t = 0U;
    m = (Mock){ .fresh = 1U, .sign = { 1, 1, 1, 1 } };
    WProbe_Init(&p, 0U);
    for (uint32_t i = 0U; i < 600U; ++i) { t += 10U; step(&m, &p, t); }
    assert(p.state == WPROBE_STEP);
    m.coast_busy = 1U;
    m.abort = 1U;
    t += 10U; step(&m, &p, t);
    assert(p.state == WPROBE_ABORTED);
    for (uint32_t i = 0U; i < 300U; ++i) { t += 10U; step(&m, &p, t); }
    assert(m.coast_calls > 5);
    assert(p.state == WPROBE_ABORTED);

    return 0;
}
