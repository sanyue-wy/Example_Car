#include "debug_stop_guard.h"
#include <string.h>

void StopGuard_Init(StopGuard *guard)
{
    if (guard == 0) { return; }
    memset(guard, 0, sizeof(*guard));
    guard->force_tx = 1U;
}

void StopGuard_Request(StopGuard *guard)
{
    if (guard == 0) { return; }
    guard->force_tx = 1U;
    guard->seeded = 0U;
    guard->state = STOP_GUARD_UNKNOWN;
}

void StopGuard_Tick(StopGuard *guard, uint32_t now_ms,
                    const StopGuard_Sample *sample,
                    uint8_t (*coast)(void *ctx), void *ctx)
{
    uint32_t period;

    if (guard == 0) { return; }
    period = guard->last_tx_ok ? STOP_GUARD_REPEAT_MS : STOP_GUARD_RETRY_MS;
    if (guard->force_tx || ((uint32_t)(now_ms - guard->last_tx_ms) >= period))
    {
        guard->force_tx = 0U;
        guard->last_tx_ms = now_ms;
        guard->tx_attempts++;
        guard->last_tx_ok = (uint8_t)((coast != 0) && (coast(ctx) == 0U));
        if (guard->last_tx_ok)
        {
            guard->tx_submitted++;
        }
        else
        {
            guard->tx_failed++;
        }
    }

    StopGuard_Observe(guard, now_ms, sample);
}

void StopGuard_Observe(StopGuard *guard, uint32_t now_ms, const StopGuard_Sample *sample)
{
    uint8_t changed = 0U;

    if (guard == 0) { return; }
    if ((sample == 0) || !sample->valid ||
        ((uint32_t)(now_ms - sample->received_ms) > STOP_GUARD_FRESH_MS))
    {
        guard->seeded = 0U;
        guard->state = STOP_GUARD_UNKNOWN;
        return;
    }
    if (guard->seeded && (sample->sequence == guard->sequence))
    {
        return; /* Re-reading a cached count never establishes stillness. */
    }
    if (!guard->seeded ||
        ((uint32_t)(sample->received_ms - guard->last_sample_ms) > STOP_GUARD_FRESH_MS))
    {
        guard->still_since_ms = sample->received_ms;
        guard->state = STOP_GUARD_UNKNOWN;
    }
    else
    {
        for (uint8_t i = 0U; i < STOP_GUARD_CHANNELS; ++i)
        {
            if (sample->count[i] != guard->previous[i]) { changed = 1U; }
        }
        if (changed)
        {
            guard->still_since_ms = sample->received_ms;
            guard->state = STOP_GUARD_MOVING;
        }
        else if ((uint32_t)(sample->received_ms - guard->still_since_ms) >=
                 STOP_GUARD_STILL_MS)
        {
            guard->state = STOP_GUARD_STILL;
        }
    }
    memcpy(guard->previous, sample->count, sizeof(guard->previous));
    guard->sequence = sample->sequence;
    guard->last_sample_ms = sample->received_ms;
    guard->seeded = 1U;
}
