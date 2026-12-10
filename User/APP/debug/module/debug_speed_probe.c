#include "debug_speed_probe.h"

#include <string.h>

/* 帧时间在中断里取 HAL_GetTick, 可能比本拍早先读到的 now_ms 大 1ms。直接做
   无符号相减会回绕成 0xFFFFFFFF, 把刚到的帧误判成"过期"并触发假停车,
   所以未来时间按 0 龄处理。 */
static uint32_t sample_age_ms(const SpeedProbe_Sample *sample, uint32_t now_ms)
{
    int32_t diff = (int32_t)(now_ms - sample->received_ms);

    return (diff > 0) ? (uint32_t)diff : 0U;
}

static uint8_t sample_is_fresh(const SpeedProbe_Sample *sample, uint32_t now_ms)
{
    return (uint8_t)(sample->valid != 0U &&
                     sample->sequence != 0U &&
                     sample_age_ms(sample, now_ms) <=
                         SPEED_PROBE_FEEDBACK_MAX_AGE_MS);
}

static uint8_t counts_equal(const int32_t a[SPEED_PROBE_CHANNELS],
                            const int32_t b[SPEED_PROBE_CHANNELS])
{
    for (uint8_t i = 0U; i < SPEED_PROBE_CHANNELS; ++i)
    {
        if (a[i] != b[i])
        {
            return 0U;
        }
    }
    return 1U;
}

static int64_t count_delta(int32_t value, int32_t baseline)
{
    return (int64_t)value - (int64_t)baseline;
}

static int32_t count_delta_clamped(int32_t value, int32_t baseline)
{
    int64_t delta = count_delta(value, baseline);
    if (delta > INT32_MAX) { return INT32_MAX; }
    if (delta < INT32_MIN) { return INT32_MIN; }
    return (int32_t)delta;
}

static void copy_counts(int32_t destination[SPEED_PROBE_CHANNELS],
                        const int32_t source[SPEED_PROBE_CHANNELS])
{
    for (uint8_t i = 0U; i < SPEED_PROBE_CHANNELS; ++i)
    {
        destination[i] = source[i];
    }
}

static void set_failure(SpeedProbe *probe, uint8_t failure)
{
    if (probe->failure == SPEED_PROBE_FAIL_NONE)
    {
        probe->failure = failure;
        probe->events |= SPEED_PROBE_EVENT_FAILED;
    }
}

static void background_coast(SpeedProbe *probe, uint32_t now_ms,
                             const SpeedProbe_IO *io)
{
    uint32_t period = probe->coast_ok ? SPEED_PROBE_COAST_MS : SPEED_PROBE_RETRY_MS;

    if ((uint32_t)(now_ms - probe->last_coast_ms) < period)
    {
        return;
    }

    probe->last_coast_ms = now_ms;
    probe->coast_ok = (uint8_t)(io->coast != 0 && io->coast(io->ctx) == 0U);
}

static void enter_wait_still(SpeedProbe *probe, const SpeedProbe_Sample *sample)
{
    probe->state = SPEED_PROBE_WAIT_STILL;
    probe->sample_seeded = 1U;
    probe->start_pending = 0U;
    probe->last_sample_sequence = sample->sequence;
    probe->still_since_ms = sample->received_ms;
    copy_counts(probe->still_count, sample->count);
}

static void enter_stopping(SpeedProbe *probe, uint32_t now_ms, uint8_t failure)
{
    if (failure != SPEED_PROBE_FAIL_NONE)
    {
        set_failure(probe, failure);
    }
    probe->state = SPEED_PROBE_STOPPING;
    probe->coast_ok = 0U;
    probe->last_coast_ms = now_ms - SPEED_PROBE_RETRY_MS;
}

void SpeedProbe_Init(SpeedProbe *probe, uint32_t now_ms)
{
    if (probe == 0)
    {
        return;
    }

    memset(probe, 0, sizeof(*probe));
    probe->state = SPEED_PROBE_WAIT_FEEDBACK;
    probe->wait_started_ms = now_ms;
    probe->last_coast_ms = now_ms - SPEED_PROBE_RETRY_MS;
}

void SpeedProbe_Tick(SpeedProbe *probe, uint32_t now_ms, const SpeedProbe_IO *io)
{
    SpeedProbe_Sample sample = {0};
    uint8_t fresh;

    if (probe == 0 || io == 0)
    {
        return;
    }

    if (probe->state == SPEED_PROBE_TERMINAL)
    {
        background_coast(probe, now_ms, io);
        return;
    }

    fresh = (uint8_t)(io->get_sample != 0 &&
                      io->get_sample(io->ctx, now_ms, &sample) != 0U &&
                      sample_is_fresh(&sample, now_ms));

    if (probe->state == SPEED_PROBE_WAIT_FEEDBACK ||
        probe->state == SPEED_PROBE_WAIT_STILL ||
        probe->state == SPEED_PROBE_ARMED)
    {
        background_coast(probe, now_ms, io);

        if (io->abort_requested != 0 && io->abort_requested(io->ctx) != 0U)
        {
            set_failure(probe, SPEED_PROBE_FAIL_ABORT);
            probe->state = SPEED_PROBE_TERMINAL;
            return;
        }

        if (probe->state != SPEED_PROBE_ARMED &&
            (uint32_t)(now_ms - probe->wait_started_ms) >=
                SPEED_PROBE_FEEDBACK_WAIT_MS)
        {
            set_failure(probe, SPEED_PROBE_FAIL_FEEDBACK);
            probe->state = SPEED_PROBE_TERMINAL;
            return;
        }

        if (fresh == 0U)
        {
            if (probe->state != SPEED_PROBE_WAIT_FEEDBACK)
            {
                probe->wait_started_ms = now_ms;
            }
            probe->state = SPEED_PROBE_WAIT_FEEDBACK;
            probe->sample_seeded = 0U;
            probe->start_pending = 0U;
            return;
        }

        if (probe->state == SPEED_PROBE_WAIT_FEEDBACK || probe->sample_seeded == 0U)
        {
            probe->wait_started_ms = now_ms;
            enter_wait_still(probe, &sample);
            return;
        }

        if (sample.sequence != probe->last_sample_sequence)
        {
            probe->last_sample_sequence = sample.sequence;
            if (counts_equal(sample.count, probe->still_count) == 0U)
            {
                probe->wait_started_ms = now_ms;
                enter_wait_still(probe, &sample);
                return;
            }

            if (probe->state == SPEED_PROBE_WAIT_STILL &&
                (uint32_t)(sample.received_ms - probe->still_since_ms) >=
                    SPEED_PROBE_STILL_MS)
            {
                probe->state = SPEED_PROBE_ARMED;
                probe->events |= SPEED_PROBE_EVENT_ARMED;
                return;
            }
        }

        if (probe->state == SPEED_PROBE_ARMED &&
            io->start_requested != 0 && io->start_requested(io->ctx) != 0U)
        {
            probe->start_pending = 1U;
        }

        if (probe->state == SPEED_PROBE_ARMED && probe->start_pending != 0U &&
            probe->coast_ok != 0U &&
            (uint32_t)(now_ms - probe->last_coast_ms) >= SPEED_PROBE_RETRY_MS)
        {
            probe->start_pending = 0U;
            copy_counts(probe->base_count, sample.count);
            probe->last_sample_sequence = sample.sequence;
            if ((io->set_speed == 0) ||
                (io->set_speed(io->ctx, SPEED_PROBE_CHANNEL,
                               SPEED_PROBE_RAW_SPEED_MMPS) != 0U))
            {
                enter_stopping(probe, now_ms, SPEED_PROBE_FAIL_COMMAND);
                return;
            }

            probe->command_started = 1U;
            probe->run_started_ms = now_ms;
            probe->state = SPEED_PROBE_RUNNING;
            probe->events |= SPEED_PROBE_EVENT_STARTED;
        }
        return;
    }

    if (probe->state == SPEED_PROBE_RUNNING)
    {
        if (io->abort_requested != 0 && io->abort_requested(io->ctx) != 0U)
        {
            enter_stopping(probe, now_ms, SPEED_PROBE_FAIL_ABORT);
            return;
        }

        if (fresh == 0U)
        {
            enter_stopping(probe, now_ms, SPEED_PROBE_FAIL_FEEDBACK);
            return;
        }

        if (sample.sequence != probe->last_sample_sequence)
        {
            probe->last_sample_sequence = sample.sequence;
            for (uint8_t i = 1U; i < SPEED_PROBE_CHANNELS; ++i)
            {
                if (count_delta(sample.count[i], probe->base_count[i]) > 5 ||
                    count_delta(sample.count[i], probe->base_count[i]) < -5)
                {
                    enter_stopping(probe, now_ms, SPEED_PROBE_FAIL_OTHER_CHANNEL);
                    return;
                }
            }

            probe->result_delta = count_delta_clamped(
                sample.count[SPEED_PROBE_CHANNEL],
                probe->base_count[SPEED_PROBE_CHANNEL]);
            if (probe->result_delta > 3)
            {
                enter_stopping(probe, now_ms, SPEED_PROBE_FAIL_WRONG_DIRECTION);
                return;
            }
            if (probe->result_delta > SPEED_PROBE_MAX_DELTA_COUNTS ||
                probe->result_delta < -SPEED_PROBE_MAX_DELTA_COUNTS)
            {
                enter_stopping(probe, now_ms, SPEED_PROBE_FAIL_TRAVEL_LIMIT);
                return;
            }
        }

        if ((uint32_t)(now_ms - probe->run_started_ms) >= SPEED_PROBE_PULSE_MS)
        {
            enter_stopping(probe, now_ms, SPEED_PROBE_FAIL_NONE);
        }
        return;
    }

    if (probe->state == SPEED_PROBE_STOPPING)
    {
        if ((uint32_t)(now_ms - probe->last_coast_ms) < SPEED_PROBE_RETRY_MS)
        {
            return;
        }

        probe->last_coast_ms = now_ms;
        probe->coast_ok = (uint8_t)(io->coast != 0 && io->coast(io->ctx) == 0U);
        if (probe->coast_ok != 0U)
        {
            probe->events |= SPEED_PROBE_EVENT_STOPPED;
            if (probe->command_started != 0U)
            {
                probe->stop_started_ms = now_ms;
                probe->state = SPEED_PROBE_WAIT_RESULT;
            }
            else
            {
                probe->state = SPEED_PROBE_TERMINAL;
            }
        }
        return;
    }

    if (probe->state == SPEED_PROBE_WAIT_RESULT)
    {
        background_coast(probe, now_ms, io);
        if (fresh != 0U && sample.sequence != probe->last_sample_sequence)
        {
            probe->last_sample_sequence = sample.sequence;
            probe->result_delta = count_delta_clamped(
                sample.count[SPEED_PROBE_CHANNEL],
                probe->base_count[SPEED_PROBE_CHANNEL]);
            if (probe->result_delta < -3)
            {
                probe->result = SPEED_PROBE_RESULT_FORWARD;
            }
            else if (probe->result_delta > 3)
            {
                probe->result = SPEED_PROBE_RESULT_REVERSE;
            }
            else
            {
                probe->result = SPEED_PROBE_RESULT_NO_MOTION;
            }
            probe->events |= SPEED_PROBE_EVENT_RESULT;
            probe->state = SPEED_PROBE_TERMINAL;
            return;
        }

        if ((uint32_t)(now_ms - probe->stop_started_ms) >=
            SPEED_PROBE_RESULT_WAIT_MS)
        {
            set_failure(probe, SPEED_PROBE_FAIL_FEEDBACK);
            probe->state = SPEED_PROBE_TERMINAL;
        }
    }
}

uint8_t SpeedProbe_TakeEvents(SpeedProbe *probe)
{
    uint8_t events;

    if (probe == 0)
    {
        return 0U;
    }

    events = probe->events;
    probe->events = 0U;
    return events;
}
