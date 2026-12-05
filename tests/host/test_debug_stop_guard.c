#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "debug_stop_guard.h"

static unsigned s_calls;
static uint8_t s_busy;

static uint8_t fake_coast(void *ctx)
{
    assert(ctx == &s_calls);
    ++s_calls;
    return s_busy;
}

static void reset(StopGuard *guard, StopGuard_Sample *sample)
{
    StopGuard_Sample empty = {0};
    *sample = empty;
    s_calls = 0;
    s_busy = 0;
    StopGuard_Init(guard);
}

static void tick(StopGuard *guard, uint32_t now, StopGuard_Sample *sample)
{
    StopGuard_Tick(guard, now, sample, fake_coast, &s_calls);
}

static void frame(StopGuard *guard, StopGuard_Sample *sample, uint32_t now)
{
    sample->sequence++;
    sample->received_ms = now;
    sample->valid = 1U;
    tick(guard, now, sample);
}

static void test_immediate_and_repeating_coast(void)
{
    StopGuard guard;
    StopGuard_Sample sample;
    reset(&guard, &sample);
    tick(&guard, 0U, &sample);
    assert(s_calls == 1 && guard.tx_submitted == 1);
    tick(&guard, 99U, &sample);
    assert(s_calls == 1);
    tick(&guard, 100U, &sample);
    assert(s_calls == 2);
    assert(guard.state == STOP_GUARD_UNKNOWN);
}

static void test_busy_retry_without_losing_stop(void)
{
    StopGuard guard;
    StopGuard_Sample sample;
    reset(&guard, &sample);
    s_busy = 1;
    tick(&guard, 0U, &sample);
    assert(guard.tx_failed == 1 && guard.tx_submitted == 0);
    tick(&guard, 19U, &sample);
    assert(s_calls == 1);
    tick(&guard, 20U, &sample);
    assert(s_calls == 2 && guard.tx_failed == 2);
    s_busy = 0;
    tick(&guard, 40U, &sample);
    assert(s_calls == 3 && guard.tx_submitted == 1);
}

static void test_cached_and_missing_frames_not_still(void)
{
    StopGuard guard;
    StopGuard_Sample sample;
    reset(&guard, &sample);
    frame(&guard, &sample, 0U);
    /* Even with a forged current timestamp, one sequence isn't new feedback. */
    sample.received_ms = 900U;
    tick(&guard, 900U, &sample);
    assert(guard.state == STOP_GUARD_UNKNOWN);
    sample.valid = 0;
    tick(&guard, 1000U, &sample);
    assert(guard.state == STOP_GUARD_UNKNOWN);
}

static void test_new_frames_verify_still_and_keep_coasting(void)
{
    StopGuard guard;
    StopGuard_Sample sample;
    reset(&guard, &sample);
    for (uint32_t t = 0U; t <= 800U; t += 100U)
    {
        frame(&guard, &sample, t);
        if (t < 800U) { assert(guard.state != STOP_GUARD_STILL); }
    }
    assert(guard.state == STOP_GUARD_STILL && s_calls == 9);
    frame(&guard, &sample, 900U);
    assert(guard.state == STOP_GUARD_STILL && s_calls == 10);
    tick(&guard, 1201U, &sample);
    assert(guard.state == STOP_GUARD_UNKNOWN);
}

static void test_request_after_still_and_repeated_requests(void)
{
    StopGuard guard;
    StopGuard_Sample sample;
    reset(&guard, &sample);
    for (uint32_t t = 0U; t <= 800U; t += 100U) { frame(&guard, &sample, t); }
    assert(guard.state == STOP_GUARD_STILL);
    StopGuard_Request(&guard); /* X after the old program would have said DONE. */
    tick(&guard, 801U, &sample);
    assert(s_calls == 10 && guard.state == STOP_GUARD_UNKNOWN);
    StopGuard_Request(&guard); /* A second X must not be ignored. */
    tick(&guard, 802U, &sample);
    assert(s_calls == 11);
    tick(&guard, 902U, &sample);
    assert(s_calls == 12);
}

static void test_any_wheel_motion_revokes_still(void)
{
    for (unsigned wheel = 0; wheel < STOP_GUARD_CHANNELS; ++wheel)
    {
        StopGuard guard;
        StopGuard_Sample sample;
        reset(&guard, &sample);
        for (uint32_t t = 0U; t <= 800U; t += 100U) { frame(&guard, &sample, t); }
        assert(guard.state == STOP_GUARD_STILL);
        sample.count[wheel] = -1;
        frame(&guard, &sample, 900U);
        assert(guard.state == STOP_GUARD_MOVING);
    }
}

static void test_feedback_gap_restarts_stationary_window(void)
{
    StopGuard guard;
    StopGuard_Sample sample;
    reset(&guard, &sample);
    frame(&guard, &sample, 0U);
    frame(&guard, &sample, 100U);
    frame(&guard, &sample, 2000U);
    assert(guard.state == STOP_GUARD_UNKNOWN);
    for (uint32_t t = 2100U; t <= 2800U; t += 100U) { frame(&guard, &sample, t); }
    assert(guard.state == STOP_GUARD_STILL);
}

static void test_retries_across_tick_wrap_and_missing_callback(void)
{
    StopGuard guard;
    StopGuard_Sample sample;
    reset(&guard, &sample);
    tick(&guard, UINT32_MAX - 50U, &sample);
    tick(&guard, 49U, &sample);
    assert(s_calls == 2);
    StopGuard_Init(&guard);
    StopGuard_Tick(&guard, 0U, &sample, 0, 0);
    assert(guard.tx_submitted == 0 && guard.tx_failed == 1);
}

static void test_rx_between_loop_time_and_feedback_snapshot(void)
{
    StopGuard guard;
    StopGuard_Sample sample;
    uint32_t loop_time = 799U;
    reset(&guard, &sample);
    for (uint32_t t = 0U; t <= 700U; t += 100U) { frame(&guard, &sample, t); }

    /* RX commits at 800 after debug_run captured 799. Pass snapshot time,
       as the hardware adapter must, rather than the old loop timestamp. */
    sample.sequence++;
    sample.received_ms = loop_time + 1U;
    tick(&guard, sample.received_ms, &sample);
    assert(guard.state == STOP_GUARD_STILL);
    for (uint32_t t = 900U; t <= 2000U; t += 100U)
    {
        sample.sequence++;
        sample.received_ms = t;
        tick(&guard, t, &sample);
        assert(guard.state == STOP_GUARD_STILL);
    }
    /* Real stale feedback must still be rejected, not clamped to age zero. */
    tick(&guard, 2301U, &sample);
    assert(guard.state == STOP_GUARD_UNKNOWN);
}

static void test_stationary_window_across_clock_wrap(void)
{
    StopGuard guard;
    StopGuard_Sample sample;
    reset(&guard, &sample);
    const uint32_t start = UINT32_MAX - 399U;
    for (uint32_t elapsed = 0U; elapsed <= 800U; elapsed += 100U)
    {
        frame(&guard, &sample, start + elapsed);
        if (elapsed < 800U) { assert(guard.state != STOP_GUARD_STILL); }
    }
    assert(guard.state == STOP_GUARD_STILL);
    tick(&guard, start + 1101U, &sample);
    assert(guard.state == STOP_GUARD_UNKNOWN);
}

int main(void)
{
    test_immediate_and_repeating_coast();
    test_busy_retry_without_losing_stop();
    test_cached_and_missing_frames_not_still();
    test_new_frames_verify_still_and_keep_coasting();
    test_request_after_still_and_repeated_requests();
    test_any_wheel_motion_revokes_still();
    test_feedback_gap_restarts_stationary_window();
    test_retries_across_tick_wrap_and_missing_callback();
    test_rx_between_loop_time_and_feedback_snapshot();
    test_stationary_window_across_clock_wrap();
    puts("ALL PASS: stop-only recovery (10 groups: retries/terminal X/freshness/still/motion/RX-time/wrap)");
    return 0;
}
