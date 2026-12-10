/* Stop-only bench recovery: no speed/hold/start operation is exposed.
 * A successful coast submission is NOT an acknowledgement from the board.
 * STILL only means all four reported counts stayed unchanged across new,
 * fresh MAll frames; the operator must also verify the physical wheels.
 */
#ifndef DEBUG_STOP_GUARD_H
#define DEBUG_STOP_GUARD_H

#include <stdint.h>

#define STOP_GUARD_CHANNELS       4U
#define STOP_GUARD_REPEAT_MS    100U
#define STOP_GUARD_RETRY_MS      20U
#define STOP_GUARD_FRESH_MS     300U
#define STOP_GUARD_STILL_MS     800U

typedef enum
{
    STOP_GUARD_UNKNOWN = 0,
    STOP_GUARD_MOVING,
    STOP_GUARD_STILL
} StopGuard_State;

typedef struct
{
    int32_t count[STOP_GUARD_CHANNELS];
    uint32_t sequence; /* increments only for a complete MAll frame */
    uint32_t received_ms;
    uint8_t valid;
} StopGuard_Sample;

typedef struct
{
    StopGuard_State state;
    int32_t previous[STOP_GUARD_CHANNELS];
    uint32_t sequence;
    uint32_t last_sample_ms;
    uint32_t still_since_ms;
    uint32_t last_tx_ms;
    uint32_t tx_attempts;
    uint32_t tx_submitted;
    uint32_t tx_failed;
    uint8_t seeded;
    uint8_t force_tx;
    uint8_t last_tx_ok;
} StopGuard;

void StopGuard_Init(StopGuard *guard);
/* May be called again after STILL/DONE or a previous abort. */
void StopGuard_Request(StopGuard *guard);
/* coast returns 0 when submitted, nonzero on BUSY/error.
 * now_ms must be captured at/after the feedback snapshot, not before it.
 * An RX ISR between an earlier time read and the snapshot could otherwise
 * make received_ms newer than now_ms and falsely invalidate freshness.
 * Keep the timestamp and count snapshot coherent at the hardware boundary.
 */
/* 只观察反馈, 不发送停车帧(停车由 Chassis_Task 负责时使用)。 */
void StopGuard_Observe(StopGuard *guard, uint32_t now_ms, const StopGuard_Sample *sample);
void StopGuard_Tick(StopGuard *guard, uint32_t now_ms,
                    const StopGuard_Sample *sample,
                    uint8_t (*coast)(void *ctx), void *ctx);

#endif
