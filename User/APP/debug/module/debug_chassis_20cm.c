#include "debug_chassis_20cm.h"

#define D20_FEEDBACK_WAIT_MS 5000U
#define D20_STABLE_MS         500U
#define D20_COUNTDOWN_MS     3000U
#define D20_NO_PROGRESS_MS    800U
#define D20_MOTION_TIMEOUT_MS 8000U

static void abort_run(Debug20 *d, const Debug20_IO *io, Debug20_Failure why)
{
    if (d->state == D20_DONE || d->state == D20_ABORTED) return;
    if (io->hold != 0) io->hold(io->ctx);
    d->failure = why;
    d->state = D20_ABORTED;
}

static void read_feedback_counters(const Debug20_IO *io, int32_t counters[D20_ENCODER_COUNT],
                                   const int32_t fallback[D20_ENCODER_COUNT])
{
    if (io->feedback_counters != 0) {
        io->feedback_counters(io->ctx, counters);
    } else {
        for (uint32_t i = 0U; i < D20_ENCODER_COUNT; ++i) counters[i] = fallback[i];
    }
}

static uint8_t counters_changed(const int32_t a[D20_ENCODER_COUNT],
                                const int32_t b[D20_ENCODER_COUNT])
{
    for (uint32_t i = 0U; i < D20_ENCODER_COUNT; ++i) {
        if (a[i] != b[i]) return 1U;
    }
    return 0U;
}

uint8_t Debug20_SetTarget(Debug20 *d, float distance_mm, float speed_mmps)
{
    if (d == 0) { return 1U; }
    if ((distance_mm > 300.0f) || (distance_mm < -300.0f)) { return 1U; }
    if ((speed_mmps < 10.0f) || (speed_mmps > 100.0f)) { return 1U; }
    d->target_mm = distance_mm;
    d->speed_mmps = speed_mmps;
    return 0U;
}

void Debug20_Init(Debug20 *d, uint32_t now_ms)
{
    d->target_mm = 200.0f;
    d->speed_mmps = 60.0f;
    d->state = D20_WAIT_FEEDBACK;
    d->failure = D20_FAIL_NONE;
    d->state_since_ms = now_ms;
    d->wait_started_ms = now_ms;
    d->last_progress_ms = now_ms;
    d->last_forward_progress_ms = now_ms;
    d->best_distance_mm = 0;
    for (uint32_t i = 0U; i < D20_ENCODER_COUNT; ++i) d->last_counters[i] = 0;
    d->started_ms = 0U;
    d->started = 0U;
}

/* 真正下发动作并进入 RUNNING; 返回 0 = 已启动, 非 0 = 启动失败 */
static uint8_t begin_motion(Debug20 *d, const Debug20_IO *io, uint32_t now_ms)
{
    /* 没有 hold 就没有任何停止路径: 一旦起跑, 中止/超时都只能置标志而不下发.
       宁可拒绝这次自检, 也不能进入"能开不能停"的状态. */
    if ((io->hold == 0) || (io->start_motion == 0)) {
        return 1U;
    }
    if (io->start_motion(io->ctx, d->target_mm, d->speed_mmps,
                         D20_MOTION_TIMEOUT_MS) == 0U) {
        return 1U;
    }
    d->started = 1U;
    d->started_ms = now_ms;
    d->last_progress_ms = now_ms;
    d->last_forward_progress_ms = now_ms;
    d->best_distance_mm = 0;
    read_feedback_counters(io, d->last_counters, d->last_counters);
    d->state = D20_RUNNING;
    return 0U;
}

void Debug20_Tick(Debug20 *d, uint32_t now_ms, const Debug20_IO *io)
{
    uint8_t fresh;
    if (d == 0 || io == 0 || d->state == D20_DONE || d->state == D20_ABORTED) return;
    if (io->estop_active != 0 && io->estop_active(io->ctx)) {
        abort_run(d, io, D20_FAIL_ESTOP);
        return;
    }
    /* The absolute acquisition deadline spans WAIT<->STABLE transitions so
     * intermittent feedback cannot keep an armed auto-motion alive forever. */
    if ((d->state == D20_WAIT_FEEDBACK || d->state == D20_STABLE) &&
        (uint32_t)(now_ms - d->wait_started_ms) >= D20_FEEDBACK_WAIT_MS) {
        abort_run(d, io, D20_FAIL_FEEDBACK_TIMEOUT);
        return;
    }
    fresh = (io->feedback_fresh != 0) ? io->feedback_fresh(io->ctx, now_ms) : 0U;
    if (d->state == D20_WAIT_FEEDBACK) {
        if (fresh) {
            d->state = D20_STABLE;
            d->state_since_ms = now_ms;
            read_feedback_counters(io, d->last_counters, d->last_counters);
        }
        return;
    }
    if (d->state == D20_STABLE) {
        if (!fresh) {
            d->state = D20_WAIT_FEEDBACK;
            d->state_since_ms = now_ms;
        } else if ((uint32_t)(now_ms - d->state_since_ms) >= D20_STABLE_MS) {
            /* 有启动命令通道时不自动跑: 先停在 ARMED 等人工确认 */
            d->state = (io->start_requested != 0) ? D20_ARMED : D20_COUNTDOWN;
            d->state_since_ms = now_ms;
        }
        return;
    }
    if (d->state == D20_ARMED) {
        /* 反馈掉了就退回重新等待, 不要带着旧基准起跑 */
        if (!fresh) {
            d->state = D20_WAIT_FEEDBACK;
            d->state_since_ms = now_ms;
            d->wait_started_ms = now_ms;
        } else if (io->start_requested != 0 && io->start_requested(io->ctx)) {
            if (begin_motion(d, io, now_ms) != 0U) {
                abort_run(d, io, D20_FAIL_START);
            }
        }
        return;
    }
    if (d->state == D20_COUNTDOWN) {
        if (!fresh) {
            abort_run(d, io, D20_FAIL_FEEDBACK_STALE);
        } else if ((uint32_t)(now_ms - d->state_since_ms) >= D20_COUNTDOWN_MS) {
            if (begin_motion(d, io, now_ms) != 0U) {
                abort_run(d, io, D20_FAIL_START);
            }
        }
        return;
    }
    if (d->state == D20_RUNNING) {
        int32_t counters[D20_ENCODER_COUNT];
        uint8_t motion = (io->motion_state != 0) ? io->motion_state(io->ctx) : 0U;
        if (!fresh) { abort_run(d, io, D20_FAIL_FEEDBACK_STALE); return; }
        read_feedback_counters(io, counters, d->last_counters);
        if (counters_changed(counters, d->last_counters)) {
            for (uint32_t i = 0U; i < D20_ENCODER_COUNT; ++i) d->last_counters[i] = counters[i];
            d->last_progress_ms = now_ms;
        }
        if (motion == 2U) {
            if (io->hold != 0) io->hold(io->ctx);
            d->state = D20_DONE;
            return;
        }
        if (motion != 0U) { abort_run(d, io, D20_FAIL_MOTION_TIMEOUT); return; }
        if ((uint32_t)(now_ms - d->started_ms) >= D20_MOTION_TIMEOUT_MS) {
            abort_run(d, io, D20_FAIL_MOTION_TIMEOUT);
            return;
        }
        /* Changing totals only proves shaft motion, not forward translation.
         * Require 2 mm of new best progress along the start heading so reverse
         * motion / turning in place cannot keep this test alive indefinitely. */
        if (io->distance_mm != 0) {
            int32_t distance = io->distance_mm(io->ctx);
            if ((int64_t)distance - (int64_t)d->best_distance_mm >= 2) {
                d->best_distance_mm = distance;
                d->last_forward_progress_ms = now_ms;
            }
            if ((uint32_t)(now_ms - d->last_forward_progress_ms) >= D20_NO_PROGRESS_MS) {
                abort_run(d, io, D20_FAIL_NO_PROGRESS);
                return;
            }
        }
        if ((uint32_t)(now_ms - d->last_progress_ms) >= D20_NO_PROGRESS_MS) {
            abort_run(d, io, D20_FAIL_NO_PROGRESS);
        }
    }
}
