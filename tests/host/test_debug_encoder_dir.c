#include <assert.h>
#include <stdint.h>
#include "debug_encoder_dir.h"

static int32_t c[ENCDIR_WHEELS];
static int32_t base[ENCDIR_WHEELS];

static uint8_t tick(EncDir_Monitor *m, uint32_t t)
{
    return EncDir_Tick(m, t, 1U, c);
}

static void start(EncDir_Monitor *m, uint8_t mask, uint32_t t0)
{
    static const uint8_t map[ENCDIR_WHEELS] = { 3U, 2U, 0U, 1U }; /* LF,LR,RF,RR -> M4,M3,M1,M2 */
    for (uint32_t i = 0U; i < ENCDIR_WHEELS; ++i) { c[i] = 0; }
    EncDir_Init(m, t0, map, mask);
    assert(tick(m, t0 + 10U) == 0U);        /* fresh -> BASELINE */
    assert(m->state == ENCDIR_BASELINE);
    assert(tick(m, t0 + 350U) == 0U);       /* still 300ms -> MEASURE */
    assert(m->state == ENCDIR_MEASURE);
    for (uint32_t i = 0U; i < ENCDIR_WHEELS; ++i) { base[i] = c[i]; }
}

int main(void)
{
    EncDir_Monitor m;
    static const uint8_t map[ENCDIR_WHEELS] = { 3U, 2U, 0U, 1U };

    /* No MAll: flag a bounded timeout, never produce a result. */
    for (uint32_t i = 0U; i < ENCDIR_WHEELS; ++i) { c[i] = 0; }
    EncDir_Init(&m, 0U, map, 0x00U);
    assert(EncDir_Tick(&m, 4999U, 0U, c) == 0U && m.feedback_timeout == 0U);
    assert(EncDir_Tick(&m, 5000U, 0U, c) == 0U && m.feedback_timeout == 1U);

    /* All wheels roll forward, raw counts increase, mask 0x00: all PASS. */
    start(&m, 0x00U, 1000U);
    for (uint32_t i = 0U; i < ENCDIR_WHEELS; ++i) { c[i] = base[i] + 100; }
    assert(tick(&m, 1100U) == 0U);
    assert(EncDir_VerdictFor(&m, 0U) == ENCDIR_WHEEL_PASS);
    assert(EncDir_VerdictFor(&m, 3U) == ENCDIR_WHEEL_PASS);
    assert(tick(&m, 2000U) == 1U);          /* 800ms still -> result */
    assert(m.state == ENCDIR_RESULT);
    assert(EncDir_SuggestedMask(&m) == 0x00U);

    /* Raw direction is judged per physical channel, then reported per logical
     * wheel through wheel_map: M1 (physical 0) is RF (logical 2). */
    start(&m, 0x00U, 3000U);
    c[0] = base[0] - 100;                    /* RF raw REV */
    assert(tick(&m, 3100U) == 0U);
    assert(EncDir_VerdictFor(&m, 2U) == ENCDIR_WHEEL_NEEDS_INVERT);
    assert(EncDir_VerdictFor(&m, 0U) == ENCDIR_WHEEL_NOT_MOVED);
    assert(tick(&m, 4000U) == 1U);
    assert(EncDir_SuggestedMask(&m) == 0x04U); /* bit2 = RF */

    /* Existing mask 0x0F means raw negative is already forward: PASS. */
    start(&m, 0x0FU, 5000U);
    c[0] = base[0] - 100;
    assert(tick(&m, 5100U) == 0U);
    assert(EncDir_VerdictFor(&m, 2U) == ENCDIR_WHEEL_PASS);
    assert(tick(&m, 6000U) == 1U);
    assert(EncDir_SuggestedMask(&m) == 0x0FU);

    /* A wheel turned both ways is not safe to auto-correct. */
    start(&m, 0x00U, 7000U);
    c[2] = base[2] + 50;                     /* LR (M3, physical 2) forward first */
    assert(tick(&m, 7100U) == 0U);
    c[2] = base[2] - 50;                     /* then reverse */
    assert(tick(&m, 7200U) == 0U);
    assert(EncDir_VerdictFor(&m, 1U) == ENCDIR_WHEEL_BOTH_DIR);
    assert(tick(&m, 8100U) == 1U);
    assert(EncDir_SuggestedMask(&m) == 0x00U); /* keep the bit untouched */

    /* Sub-threshold jitter neither counts as movement nor keeps still timer alive. */
    start(&m, 0x00U, 9000U);
    c[0] = base[0] + 10;
    assert(tick(&m, 9100U) == 0U);
    assert(EncDir_VerdictFor(&m, 2U) == ENCDIR_WHEEL_NOT_MOVED);
    assert(tick(&m, 9900U) == 0U);          /* observed_mask is still 0 */
    assert(m.state == ENCDIR_MEASURE);

    /* After a result the monitor re-arms and the next push uses a new baseline. */
    c[0] = base[0] - 100;
    assert(tick(&m, 10000U) == 0U);
    assert(tick(&m, 11000U) == 1U);
    assert(tick(&m, 14000U) == 0U);
    assert(m.state == ENCDIR_BASELINE);     /* 3s still -> re-arm */
    assert(tick(&m, 14350U) == 0U);
    assert(m.state == ENCDIR_MEASURE);      /* fresh baseline captured */
    for (uint32_t i = 0U; i < ENCDIR_WHEELS; ++i) { c[i] += 500; }
    assert(tick(&m, 14400U) == 0U);
    assert(EncDir_VerdictFor(&m, 2U) == ENCDIR_WHEEL_PASS); /* +400 from new base */
    assert(tick(&m, 15300U) == 1U);

    return 0;
}
