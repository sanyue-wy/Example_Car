#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "debug_speed_probe.h"

typedef struct
{
    SpeedProbe_Sample sample;
    uint8_t start;
    uint8_t abort;
    uint8_t speed_calls;
    uint8_t coast_calls;
    uint8_t speed_result;
    uint8_t channel;
    int16_t speed_mmps;
} FakeIO;

static uint8_t fake_sample(void *ctx, uint32_t now_ms, SpeedProbe_Sample *sample)
{
    FakeIO *fake = (FakeIO *)ctx;
    (void)now_ms;
    *sample = fake->sample;
    return sample->valid;
}

static uint8_t fake_start(void *ctx)
{
    return ((FakeIO *)ctx)->start;
}

static uint8_t fake_abort(void *ctx)
{
    return ((FakeIO *)ctx)->abort;
}

static uint8_t fake_set_speed(void *ctx, uint8_t channel, int16_t speed_mmps)
{
    FakeIO *fake = (FakeIO *)ctx;
    fake->speed_calls++;
    fake->channel = channel;
    fake->speed_mmps = speed_mmps;
    return fake->speed_result;
}

static uint8_t fake_coast(void *ctx)
{
    ((FakeIO *)ctx)->coast_calls++;
    return 0U;
}

static SpeedProbe_IO make_io(FakeIO *fake)
{
    SpeedProbe_IO io = {
        fake_sample,
        fake_start,
        fake_abort,
        fake_set_speed,
        fake_coast,
        fake
    };
    return io;
}

static void seed_armed(SpeedProbe *probe, FakeIO *fake, const SpeedProbe_IO *io)
{
    SpeedProbe_Init(probe, 0U);
    fake->sample.valid = 1U;
    fake->sample.sequence = 1U;
    fake->sample.received_ms = 0U;
    SpeedProbe_Tick(probe, 0U, io);

    for (uint32_t now = 100U; now <= SPEED_PROBE_STILL_MS; now += 100U)
    {
        fake->sample.sequence++;
        fake->sample.received_ms = now;
        SpeedProbe_Tick(probe, now, io);
    }
    assert(probe->state == SPEED_PROBE_ARMED);
}

static void test_armed_waits_for_start_beyond_feedback_deadline(void)
{
    SpeedProbe probe;
    FakeIO fake;
    SpeedProbe_IO io;

    memset(&fake, 0, sizeof(fake));
    io = make_io(&fake);
    seed_armed(&probe, &fake, &io);

    fake.sample.sequence++;
    fake.sample.received_ms = 6000U;
    SpeedProbe_Tick(&probe, 6000U, &io);
    assert(probe.state == SPEED_PROBE_ARMED);
    assert(fake.speed_calls == 0U);

    fake.start = 1U;
    SpeedProbe_Tick(&probe, 6010U, &io);
    fake.start = 0U;
    assert(probe.state == SPEED_PROBE_ARMED);
    SpeedProbe_Tick(&probe, 6020U, &io);
    assert(probe.state == SPEED_PROBE_RUNNING);
    assert(fake.speed_calls == 1U);
}

static void test_single_pulse_and_forward_result(void)
{
    SpeedProbe probe;
    FakeIO fake;
    SpeedProbe_IO io;
    uint8_t events;

    memset(&fake, 0, sizeof(fake));
    io = make_io(&fake);
    seed_armed(&probe, &fake, &io);

    fake.start = 1U;
    SpeedProbe_Tick(&probe, 810U, &io);
    fake.start = 0U;
    assert(probe.state == SPEED_PROBE_ARMED);
    assert(fake.speed_calls == 0U);

    SpeedProbe_Tick(&probe, 840U, &io);
    assert(probe.state == SPEED_PROBE_RUNNING);
    assert(fake.speed_calls == 1U);
    assert(fake.channel == SPEED_PROBE_CHANNEL);
    assert(fake.speed_mmps == SPEED_PROBE_RAW_SPEED_MMPS);

    fake.sample.sequence++;
    fake.sample.received_ms = 900U;
    fake.sample.count[SPEED_PROBE_CHANNEL] = -20;
    SpeedProbe_Tick(&probe, 900U, &io);
    assert(probe.state == SPEED_PROBE_RUNNING);

    SpeedProbe_Tick(&probe, 960U, &io);
    assert(probe.state == SPEED_PROBE_STOPPING);
    SpeedProbe_Tick(&probe, 960U, &io);
    assert(probe.state == SPEED_PROBE_WAIT_RESULT);
    assert(fake.coast_calls > 0U);

    fake.sample.sequence++;
    fake.sample.received_ms = 1000U;
    fake.sample.count[SPEED_PROBE_CHANNEL] = -80;
    SpeedProbe_Tick(&probe, 1000U, &io);
    assert(probe.state == SPEED_PROBE_TERMINAL);
    assert(probe.result == SPEED_PROBE_RESULT_FORWARD);
    assert(probe.result_delta == -80);

    events = SpeedProbe_TakeEvents(&probe);
    assert((events & SPEED_PROBE_EVENT_ARMED) != 0U);
    assert((events & SPEED_PROBE_EVENT_STARTED) != 0U);
    assert((events & SPEED_PROBE_EVENT_STOPPED) != 0U);
    assert((events & SPEED_PROBE_EVENT_RESULT) != 0U);
    assert(fake.speed_calls == 1U);

    SpeedProbe_Tick(&probe, 1200U, &io);
    assert(fake.speed_calls == 1U);
    assert(fake.coast_calls >= 2U);
}

static void test_abort_coasts_and_does_not_retry_speed(void)
{
    SpeedProbe probe;
    FakeIO fake;
    SpeedProbe_IO io;
    uint8_t coast_before_abort;

    memset(&fake, 0, sizeof(fake));
    io = make_io(&fake);
    seed_armed(&probe, &fake, &io);

    fake.start = 1U;
    SpeedProbe_Tick(&probe, 830U, &io);
    fake.start = 0U;
    assert(fake.speed_calls == 1U);
    coast_before_abort = fake.coast_calls;

    fake.abort = 1U;
    SpeedProbe_Tick(&probe, 840U, &io);
    assert(probe.state == SPEED_PROBE_STOPPING);
    SpeedProbe_Tick(&probe, 860U, &io);
    assert(probe.state == SPEED_PROBE_WAIT_RESULT);
    assert(fake.coast_calls > coast_before_abort);
    assert(fake.speed_calls == 1U);
    assert(probe.failure == SPEED_PROBE_FAIL_ABORT);
}

static void test_wrong_direction_stops_immediately(void)
{
    SpeedProbe probe;
    FakeIO fake;
    SpeedProbe_IO io;

    memset(&fake, 0, sizeof(fake));
    io = make_io(&fake);
    seed_armed(&probe, &fake, &io);
    fake.start = 1U;
    SpeedProbe_Tick(&probe, 830U, &io);
    fake.start = 0U;

    fake.sample.sequence++;
    fake.sample.received_ms = 900U;
    fake.sample.count[SPEED_PROBE_CHANNEL] = 8;
    SpeedProbe_Tick(&probe, 900U, &io);
    assert(probe.state == SPEED_PROBE_STOPPING);
    assert(probe.failure == SPEED_PROBE_FAIL_WRONG_DIRECTION);

    SpeedProbe_Tick(&probe, 920U, &io);
    assert(probe.state == SPEED_PROBE_WAIT_RESULT);
    assert(fake.coast_calls > 0U);
    assert(fake.speed_calls == 1U);
}

static void test_other_channel_motion_stops(void)
{
    SpeedProbe probe;
    FakeIO fake;
    SpeedProbe_IO io;

    memset(&fake, 0, sizeof(fake));
    io = make_io(&fake);
    seed_armed(&probe, &fake, &io);
    fake.start = 1U;
    SpeedProbe_Tick(&probe, 830U, &io);
    fake.start = 0U;

    fake.sample.sequence++;
    fake.sample.received_ms = 900U;
    fake.sample.count[1] = -6;
    SpeedProbe_Tick(&probe, 900U, &io);
    assert(probe.state == SPEED_PROBE_STOPPING);
    assert(probe.failure == SPEED_PROBE_FAIL_OTHER_CHANNEL);
    SpeedProbe_Tick(&probe, 920U, &io);
    assert(probe.state == SPEED_PROBE_WAIT_RESULT);
    assert(fake.speed_calls == 1U);
}

static void test_busy_speed_submission_coasts_without_retry(void)
{
    SpeedProbe probe;
    FakeIO fake;
    SpeedProbe_IO io;

    memset(&fake, 0, sizeof(fake));
    io = make_io(&fake);
    seed_armed(&probe, &fake, &io);
    fake.speed_result = 1U;
    fake.start = 1U;
    SpeedProbe_Tick(&probe, 830U, &io);
    fake.start = 0U;

    assert(probe.state == SPEED_PROBE_STOPPING);
    assert(probe.failure == SPEED_PROBE_FAIL_COMMAND);
    SpeedProbe_Tick(&probe, 850U, &io);
    assert(probe.state == SPEED_PROBE_TERMINAL);
    assert(fake.speed_calls == 1U);
    assert(fake.coast_calls > 0U);
}

/* 中断里的帧时间可能比本拍 now 大 1ms; 这种"未来时间戳"必须仍算新鲜,
   否则无符号相减回绕成 0xFFFFFFFF, 会把刚到的帧误判成过期并假停车. */
static void test_future_frame_timestamp_is_fresh(void)
{
    SpeedProbe probe;
    FakeIO fake;
    SpeedProbe_IO io;

    memset(&fake, 0, sizeof(fake));
    io = make_io(&fake);
    seed_armed(&probe, &fake, &io);

    fake.start = 1U;
    SpeedProbe_Tick(&probe, 810U, &io);
    fake.start = 0U;
    SpeedProbe_Tick(&probe, 840U, &io);
    assert(probe.state == SPEED_PROBE_RUNNING);

    fake.sample.sequence++;
    fake.sample.received_ms = 851U;
    fake.sample.count[SPEED_PROBE_CHANNEL] = -5;
    SpeedProbe_Tick(&probe, 850U, &io);
    assert(probe.state == SPEED_PROBE_RUNNING);
    assert(probe.failure == SPEED_PROBE_FAIL_NONE);
}

static void test_feedback_timeout_never_starts_motion(void)
{
    SpeedProbe probe;
    FakeIO fake;
    SpeedProbe_IO io;

    memset(&fake, 0, sizeof(fake));
    io = make_io(&fake);
    SpeedProbe_Init(&probe, 0U);
    SpeedProbe_Tick(&probe, 0U, &io);
    SpeedProbe_Tick(&probe, SPEED_PROBE_FEEDBACK_WAIT_MS, &io);

    assert(probe.state == SPEED_PROBE_TERMINAL);
    assert(probe.failure == SPEED_PROBE_FAIL_FEEDBACK);
    assert(fake.speed_calls == 0U);
}

int main(void)
{
    test_armed_waits_for_start_beyond_feedback_deadline();
    test_single_pulse_and_forward_result();
    test_abort_coasts_and_does_not_retry_speed();
    test_wrong_direction_stops_immediately();
    test_other_channel_motion_stops();
    test_busy_speed_submission_coasts_without_retry();
    test_future_frame_timestamp_is_fresh();
    test_feedback_timeout_never_starts_motion();
    puts("ALL PASS: bounded single-channel speed probe");
    return 0;
}
