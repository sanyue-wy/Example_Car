#ifndef __DEBUG_SPEED_PROBE_H__
#define __DEBUG_SPEED_PROBE_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SPEED_PROBE_CHANNELS             4U
#define SPEED_PROBE_CHANNEL              0U  /* One-shot test is fixed to physical M1. */
#define SPEED_PROBE_RAW_SPEED_MMPS      (-50)
#define SPEED_PROBE_FEEDBACK_MAX_AGE_MS 1500U
#define SPEED_PROBE_STILL_MS            800U
#define SPEED_PROBE_FEEDBACK_WAIT_MS   5000U
#define SPEED_PROBE_PULSE_MS            120U
#define SPEED_PROBE_RESULT_WAIT_MS     3000U
#define SPEED_PROBE_MAX_DELTA_COUNTS    300
#define SPEED_PROBE_COAST_MS            100U
#define SPEED_PROBE_RETRY_MS             20U

#define SPEED_PROBE_EVENT_ARMED          0x01U
#define SPEED_PROBE_EVENT_STARTED        0x02U
#define SPEED_PROBE_EVENT_STOPPED        0x04U
#define SPEED_PROBE_EVENT_RESULT         0x08U
#define SPEED_PROBE_EVENT_FAILED         0x10U

#define SPEED_PROBE_RESULT_FORWARD       1U  /* Forward M1 rotation should count negative. */
#define SPEED_PROBE_RESULT_REVERSE       2U
#define SPEED_PROBE_RESULT_NO_MOTION     3U

#define SPEED_PROBE_FAIL_NONE             0U
#define SPEED_PROBE_FAIL_ABORT            1U
#define SPEED_PROBE_FAIL_FEEDBACK         2U
#define SPEED_PROBE_FAIL_COMMAND          3U
#define SPEED_PROBE_FAIL_OTHER_CHANNEL    4U
#define SPEED_PROBE_FAIL_WRONG_DIRECTION  5U
#define SPEED_PROBE_FAIL_TRAVEL_LIMIT     6U

typedef enum
{
    SPEED_PROBE_WAIT_FEEDBACK = 0,
    SPEED_PROBE_WAIT_STILL,
    SPEED_PROBE_ARMED,
    SPEED_PROBE_RUNNING,
    SPEED_PROBE_STOPPING,
    SPEED_PROBE_WAIT_RESULT,
    SPEED_PROBE_TERMINAL
} SpeedProbe_State;

typedef struct
{
    uint8_t valid;
    uint32_t sequence;
    uint32_t received_ms;
    int32_t count[SPEED_PROBE_CHANNELS];
} SpeedProbe_Sample;

typedef struct
{
    uint8_t (*get_sample)(void *ctx, uint32_t now_ms, SpeedProbe_Sample *sample);
    uint8_t (*start_requested)(void *ctx);
    uint8_t (*abort_requested)(void *ctx);
    uint8_t (*set_speed)(void *ctx, uint8_t channel, int16_t speed_mmps);
    uint8_t (*coast)(void *ctx);
    void *ctx;
} SpeedProbe_IO;

typedef struct
{
    SpeedProbe_State state;
    uint8_t events;
    uint8_t failure;
    uint8_t result;
    uint8_t sample_seeded;
    uint8_t command_started;
    uint8_t coast_ok;
    uint8_t start_pending;
    uint32_t wait_started_ms;
    uint32_t still_since_ms;
    uint32_t last_sample_sequence;
    uint32_t run_started_ms;
    uint32_t stop_started_ms;
    uint32_t last_coast_ms;
    int32_t still_count[SPEED_PROBE_CHANNELS];
    int32_t base_count[SPEED_PROBE_CHANNELS];
    int32_t result_delta;
} SpeedProbe;

void SpeedProbe_Init(SpeedProbe *probe, uint32_t now_ms);
void SpeedProbe_Tick(SpeedProbe *probe, uint32_t now_ms, const SpeedProbe_IO *io);
uint8_t SpeedProbe_TakeEvents(SpeedProbe *probe);

#ifdef __cplusplus
}
#endif

#endif
