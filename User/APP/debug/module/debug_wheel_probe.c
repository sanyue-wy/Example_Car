#include "debug_wheel_probe.h"

#define WPROBE_FEEDBACK_WAIT_MS   5000U
#define WPROBE_FEEDBACK_STABLE_MS  300U
#define WPROBE_ARM_MS             5000U
#define WPROBE_STEP_MS             250U
#define WPROBE_STOP_SETTLE_MS      500U
#define WPROBE_STOP_MAX_MS        1500U  /* 停不下来也不能永远卡死: 带警告继续 */
#define WPROBE_TX_REFRESH_MS       150U  /* 同一级重发; 主循环比 115200 快得多 */
#define WPROBE_TX_RETRY_MS          20U  /* 本级首帧 BUSY 后的重试间隔 */
#define WPROBE_COAST_RETRY_MS       50U
#define WPROBE_TERMINAL_COAST_MS   100U  /* 终态持续零输出, 直到人工断电 */
#define WPROBE_MOVE_COUNTS          30
#define WPROBE_RUN_LIMIT_MS      40000U  /* 整个探测的硬上限, 防止状态机卡住 */
#define WPROBE_FEEDBACK_LOST_MS   6000U  /* 超过这么久没有 MAll 才认为反馈真的丢了 */

/* 从很小开始逐级加大: 驱动板是否自动叠加死区、电机静摩擦都未知.
   2000/3600 约 55% 占空比, 只用于架空短脉冲. */
static const int16_t s_levels[WPROBE_LEVEL_NUM] = {
    100, 200, 400, 600, 800, 1200, 1600, 2000
};

static int32_t diff_clamped(int32_t now_count, int32_t base)
{
    int64_t d = (int64_t)now_count - (int64_t)base;
    if (d > 0x3FFFFFFFLL) { return 0x3FFFFFFF; }
    if (d < -0x3FFFFFFFLL) { return -0x3FFFFFFF; }
    return (int32_t)d;
}

static void read_counts(const WProbe_IO *io, int32_t out[WPROBE_CHANNELS])
{
    if ((io->read_counts != 0) && (out != 0))
    {
        io->read_counts(io->ctx, out);
        return;
    }
    for (uint32_t i = 0U; i < WPROBE_CHANNELS; ++i) { out[i] = 0; }
}

/* WAIT/ARM 阶段也要压住闭环: 实车日志显示初始化 $spd:0 后轮子仍在自激,
   所以不能"什么都不发"地等 5 秒. */
static void background_coast(WProbe *p, const WProbe_IO *io, uint32_t now_ms)
{
    if ((uint32_t)(now_ms - p->last_tx_ms) < WPROBE_TERMINAL_COAST_MS)
    {
        return;
    }
    p->last_tx_ms = now_ms;
    if (io->coast != 0)
    {
        (void)io->coast(io->ctx);
    }
}

static void request_stop(WProbe *p)
{
    p->state = WPROBE_STOP;
    p->coast_ok = 0U;
    p->still_ok = 0U;
    p->level_started = 0U;
    p->last_tx_ms = 0U;   /* 立刻允许第一帧 coast */
}

static uint8_t counts_same(const int32_t a[WPROBE_CHANNELS], const int32_t b[WPROBE_CHANNELS])
{
    for (uint32_t i = 0U; i < WPROBE_CHANNELS; ++i)
    {
        if (a[i] != b[i]) { return 0U; }
    }
    return 1U;
}

static void begin_direction(WProbe *p, const WProbe_IO *io, uint32_t now_ms)
{
    int32_t counts[WPROBE_CHANNELS];

    read_counts(io, counts);
    for (uint32_t i = 0U; i < WPROBE_CHANNELS; ++i) { p->base[i] = counts[i]; }
    p->level_idx = 0U;
    p->moved_at_level = 0U;
    p->level_started = 0U;
    p->last_tx_ms = now_ms;
    p->state = WPROBE_STEP;
    p->state_ms = now_ms;
    p->event |= WPROBE_EV_LEVEL_CHANGED;
}

void WProbe_Init(WProbe *p, uint32_t now_ms)
{
    if (p == 0)
    {
        return;
    }
    p->state = WPROBE_WAIT_FEEDBACK;
    p->ch = 0U;
    p->dir = 1;
    p->level_idx = 0U;
    p->event = 0U;
    p->start_ms = now_ms;
    p->state_ms = now_ms;
    p->wait_ms = now_ms;
    p->coast_ms = now_ms;
    p->last_fresh_ms = now_ms;
    p->moved_at_level = 0U;
    p->level_started = 0U;
    p->coast_ok = 0U;
    p->last_tx_ms = now_ms - WPROBE_TERMINAL_COAST_MS; /* 立刻补一帧零输出 */
    for (uint32_t i = 0U; i < WPROBE_CHANNELS; ++i)
    {
        p->base[i] = 0;
        p->delta_pos[i] = 0;
        p->delta_neg[i] = 0;
        p->pwm_pos[i] = 0;
        p->pwm_neg[i] = 0;
        p->still_ref[i] = 0;
    }
    p->still_ok = 0U;
}

void WProbe_Tick(WProbe *p, uint32_t now_ms, const WProbe_IO *io)
{
    uint8_t fresh;
    int32_t counts[WPROBE_CHANNELS];

    if ((p == 0) || (io == 0))
    {
        return;
    }

    if ((p->state != WPROBE_DONE) && (p->state != WPROBE_ABORTED) &&
        ((uint32_t)(now_ms - p->start_ms) >= WPROBE_RUN_LIMIT_MS))
    {
        p->event |= WPROBE_EV_ABORTED;
        p->state = WPROBE_ABORTED;
        p->coast_ms = now_ms;
        p->last_tx_ms = now_ms - WPROBE_TERMINAL_COAST_MS;
        return;
    }

    if ((p->state != WPROBE_DONE) && (p->state != WPROBE_ABORTED) &&
        (io->abort_requested != 0) && (io->abort_requested(io->ctx) != 0U))
    {
        p->event |= WPROBE_EV_ABORTED;
        p->state = WPROBE_ABORTED;
        p->coast_ms = now_ms;
        p->last_tx_ms = now_ms - WPROBE_TERMINAL_COAST_MS;
        p->coast_ok = 0U;
        return;
    }

    fresh = (io->feedback_fresh != 0) ? io->feedback_fresh(io->ctx, now_ms) : 0U;
    if (fresh != 0U)
    {
        p->last_fresh_ms = now_ms;
    }

    switch (p->state)
    {
        case WPROBE_WAIT_FEEDBACK:
            background_coast(p, io, now_ms);
            if (fresh)
            {
                if ((uint32_t)(now_ms - p->wait_ms) >= WPROBE_FEEDBACK_STABLE_MS)
                {
                    p->state = WPROBE_ARM;
                    p->state_ms = now_ms;
                    p->event |= WPROBE_EV_ARMED;
                }
            }
            else
            {
                p->wait_ms = now_ms;
                if ((uint32_t)(now_ms - p->state_ms) >= WPROBE_FEEDBACK_WAIT_MS)
                {
                    p->event |= WPROBE_EV_FEEDBACK_TIMEOUT;
                    p->state = WPROBE_ABORTED;
                    p->coast_ms = now_ms;
                    p->last_tx_ms = now_ms - WPROBE_TERMINAL_COAST_MS;
                }
            }
            break;

        case WPROBE_ARM:
            background_coast(p, io, now_ms);
            /* 单帧迟到不能把 5 秒倒计时推倒重来: 驱动板的 MAll 周期可能
               本来就慢(实车日志里出现过 1~4s 间隔). 只有长时间无帧才退回. */
            if ((uint32_t)(now_ms - p->last_fresh_ms) >= WPROBE_FEEDBACK_LOST_MS)
            {
                p->state = WPROBE_WAIT_FEEDBACK;
                p->wait_ms = now_ms;
                p->state_ms = now_ms;
                break;
            }
            if ((uint32_t)(now_ms - p->state_ms) >= WPROBE_ARM_MS)
            {
                /* 第一路也要在计数静止后才取基准; 最多再等 3s.
                   轮子若一直自激, 强行开测会把惯性误当成 PWM 响应. */
                read_counts(io, counts);
                if (p->still_ok == 0U)
                {
                    for (uint32_t i = 0U; i < WPROBE_CHANNELS; ++i) { p->still_ref[i] = counts[i]; }
                    p->still_ok = 1U;
                    p->coast_ms = now_ms;
                }
                else if (!counts_same(counts, p->still_ref))
                {
                    for (uint32_t i = 0U; i < WPROBE_CHANNELS; ++i) { p->still_ref[i] = counts[i]; }
                    p->coast_ms = now_ms;
                }
                else if ((uint32_t)(now_ms - p->coast_ms) >= WPROBE_STOP_SETTLE_MS)
                {
                    p->still_ok = 0U;
                    p->ch = 0U;
                    p->dir = 1;
                    begin_direction(p, io, now_ms);
                }
                else if ((uint32_t)(now_ms - p->state_ms) >= (WPROBE_ARM_MS + 3000U))
                {
                    p->event |= WPROBE_EV_SETTLE_TIMEOUT;
                    p->still_ok = 0U;
                    p->ch = 0U;
                    p->dir = 1;
                    begin_direction(p, io, now_ms);
                }
            }
            break;

        case WPROBE_STEP:
            if ((uint32_t)(now_ms - p->last_fresh_ms) >= WPROBE_FEEDBACK_LOST_MS)
            {
                /* 长时间完全没有 MAll: 停, 不能"盲开"继续加大 PWM.
                   短暂迟到(驱动板周期慢)允许继续, 否则会误判"没动". */
                p->event |= WPROBE_EV_ABORTED;
                request_stop(p);
                p->coast_ms = now_ms;
                break;
            }

            if (p->level_started == 0U)
            {
                /* 本级首帧: 只有真正提交成功后才开始 250ms 计量窗口.
                   主循环远快于串口, 必须限频, 否则 busy 会把窗口一直重置. */
                if ((uint32_t)(now_ms - p->last_tx_ms) >= WPROBE_TX_RETRY_MS)
                {
                    p->last_tx_ms = now_ms;
                    if ((io->set_pwm == 0) ||
                        (io->set_pwm(io->ctx, p->ch, WProbe_CurrentPwm(p)) == 0U))
                    {
                        p->level_started = 1U;
                        p->state_ms = now_ms;
                    }
                }
                if (p->level_started == 0U)
                {
                    break;
                }
            }
            else if ((uint32_t)(now_ms - p->last_tx_ms) >= WPROBE_TX_REFRESH_MS)
            {
                /* 保持型指令低频重发, 防单帧丢失; 忙也不打断计量窗口 */
                p->last_tx_ms = now_ms;
                if (io->set_pwm != 0)
                {
                    (void)io->set_pwm(io->ctx, p->ch, WProbe_CurrentPwm(p));
                }
            }

            if ((uint32_t)(now_ms - p->state_ms) >= WPROBE_STEP_MS)
            {
                int32_t d;
                read_counts(io, counts);
                d = diff_clamped(counts[p->ch], p->base[p->ch]);
                if ((d >= WPROBE_MOVE_COUNTS) || (d <= -WPROBE_MOVE_COUNTS))
                {
                    if (p->dir > 0)
                    {
                        p->delta_pos[p->ch] = d;
                        p->pwm_pos[p->ch] = (int16_t)(p->dir * s_levels[p->level_idx]);
                    }
                    else
                    {
                        p->delta_neg[p->ch] = d;
                        p->pwm_neg[p->ch] = (int16_t)(p->dir * s_levels[p->level_idx]);
                    }
                    p->moved_at_level = 1U;
                    p->event |= WPROBE_EV_MOTION;
                    request_stop(p);
                    p->coast_ms = now_ms;
                    break;
                }

                ++p->level_idx;
                if (p->level_idx >= WPROBE_LEVEL_NUM)
                {
                    p->event |= WPROBE_EV_NO_MOTION;
                    request_stop(p);
                    p->coast_ms = now_ms;
                    break;
                }
                p->state_ms = now_ms;
                p->level_started = 0U;
                p->last_tx_ms = now_ms;
                p->event |= WPROBE_EV_LEVEL_CHANGED;
            }
            break;

        case WPROBE_STOP:
            /* 成功后再收到的 BUSY 只是刷新失败, 不能把已确认的 coast 打回未完成,
               否则 still_ok 会被反复清零, 永远等不到静止. */
            if ((uint32_t)(now_ms - p->last_tx_ms) >=
                (p->coast_ok != 0U ? 200U : WPROBE_COAST_RETRY_MS))
            {
                p->last_tx_ms = now_ms;
                if (io->coast != 0)
                {
                    if (io->coast(io->ctx) == 0U)
                    {
                        if (p->coast_ok == 0U)
                        {
                            p->coast_ok = 1U;
                            p->coast_ms = now_ms;
                        }
                    }
                    else if (p->coast_ok == 0U)
                    {
                        p->still_ok = 0U;
                    }
                }
                else
                {
                    p->coast_ok = 1U;
                    p->coast_ms = now_ms;
                }
            }

            if (p->coast_ok == 0U)
            {
                break;
            }
            /* 必须等计数真正静止后再取下一方向基准, 否则残余滑行会被
               误判成新方向的动作, 得出相反的相序结论。
               但驱动板若根本不响应 $pwm:0, 就会永远等不到静止, 所以设上限;
               超限带警告继续, 保证四路都能测完. */
            if ((uint32_t)(now_ms - p->coast_ms) >= WPROBE_STOP_MAX_MS)
            {
                p->event |= WPROBE_EV_SETTLE_TIMEOUT;
                p->still_ok = 0U;
            }
            else
            {
                read_counts(io, counts);
                if (p->still_ok == 0U)
                {
                    for (uint32_t i = 0U; i < WPROBE_CHANNELS; ++i) { p->still_ref[i] = counts[i]; }
                    p->still_ok = 1U;
                    p->state_ms = now_ms;
                    break;
                }
                if (!counts_same(counts, p->still_ref))
                {
                    for (uint32_t i = 0U; i < WPROBE_CHANNELS; ++i) { p->still_ref[i] = counts[i]; }
                    p->state_ms = now_ms;
                    break;
                }
                if ((uint32_t)(now_ms - p->state_ms) < WPROBE_STOP_SETTLE_MS)
                {
                    break;
                }
                p->still_ok = 0U;
            }

            if (p->dir > 0)
            {
                p->dir = -1;
                begin_direction(p, io, now_ms);
            }
            else
            {
                ++p->ch;
                p->dir = 1;
                if (p->ch >= WPROBE_CHANNELS)
                {
                    p->state = WPROBE_DONE;
                    p->event |= WPROBE_EV_FINISHED;
                    p->coast_ms = now_ms;
                    p->last_tx_ms = now_ms - WPROBE_TERMINAL_COAST_MS;
                }
                else
                {
                    begin_direction(p, io, now_ms);
                }
            }
            break;

        case WPROBE_DONE:
        case WPROBE_ABORTED:
        default:
            /* 终态仍然周期补发零输出: 防止最后一帧非零指令被 UART 延迟提交 */
            if ((uint32_t)(now_ms - p->last_tx_ms) >= WPROBE_TERMINAL_COAST_MS)
            {
                p->last_tx_ms = now_ms;
                if (io->coast != 0)
                {
                    (void)io->coast(io->ctx);
                }
            }
            break;
    }
}

int16_t WProbe_CurrentPwm(const WProbe *p)
{
    if ((p == 0) || (p->state != WPROBE_STEP) || (p->level_idx >= WPROBE_LEVEL_NUM))
    {
        return 0;
    }
    return (int16_t)((p->dir > 0) ? s_levels[p->level_idx] : -s_levels[p->level_idx]);
}

uint8_t WProbe_EncoderMatchesPwm(const WProbe *p, uint8_t ch)
{
    if ((p == 0) || (ch >= WPROBE_CHANNELS))
    {
        return 0xFFU;
    }
    if ((p->pwm_pos[ch] == 0) || (p->pwm_neg[ch] == 0))
    {
        return 0xFFU; /* 至少一个方向没动, 不能判定相序 */
    }
    if ((p->delta_pos[ch] > 0) && (p->delta_neg[ch] < 0))
    {
        return 1U;
    }
    if ((p->delta_pos[ch] < 0) && (p->delta_neg[ch] > 0))
    {
        return 0U;
    }
    return 2U;
}
