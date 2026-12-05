#include "debug_encoder_dir.h"

/* int32 差值先按 int64 计算, 避免极端计数下 UB; 结果只需要判断符号和阈值 */
static int32_t diff_clamped(int32_t now_count, int32_t base)
{
    int64_t d = (int64_t)now_count - (int64_t)base;
    if (d > 0x3FFFFFFFLL) { return 0x3FFFFFFF; }
    if (d < -0x3FFFFFFFLL) { return -0x3FFFFFFF; }
    return (int32_t)d;
}

static void clear_observations(EncDir_Monitor *m)
{
    for (uint32_t i = 0U; i < ENCDIR_WHEELS; ++i)
    {
        m->raw_dir[i] = 0;
        m->mixed[i] = 0U;
        m->delta[i] = 0;
    }
    m->observed_mask = 0U;
    m->result_ready = 0U;
}

static uint8_t counts_changed(const int32_t a[ENCDIR_WHEELS], const int32_t b[ENCDIR_WHEELS])
{
    for (uint32_t i = 0U; i < ENCDIR_WHEELS; ++i)
    {
        if (a[i] != b[i]) { return 1U; }
    }
    return 0U;
}

void EncDir_Init(EncDir_Monitor *m, uint32_t now_ms,
                 const uint8_t wheel_map[ENCDIR_WHEELS], uint8_t invert_mask)
{
    if (m == 0)
    {
        return;
    }

    m->state = ENCDIR_WAIT_FEEDBACK;
    m->invert_mask = invert_mask;
    for (uint32_t i = 0U; i < ENCDIR_WHEELS; ++i)
    {
        m->wheel_map[i] = (wheel_map != 0) ? wheel_map[i] : (uint8_t)i;
        m->baseline[i] = 0;
        m->last_count[i] = 0;
    }
    clear_observations(m);
    m->state_ms = now_ms;
    m->wait_ms = now_ms;
    m->feedback_timeout = 0U;
}

uint8_t EncDir_Tick(EncDir_Monitor *m, uint32_t now_ms,
                    uint8_t fresh, const int32_t counts[ENCDIR_WHEELS])
{
    uint8_t changed;

    if ((m == 0) || (counts == 0))
    {
        return 0U;
    }

    switch (m->state)
    {
        case ENCDIR_WAIT_FEEDBACK:
            if (fresh)
            {
                for (uint32_t i = 0U; i < ENCDIR_WHEELS; ++i) { m->last_count[i] = counts[i]; }
                m->state = ENCDIR_BASELINE;
                m->state_ms = now_ms;
            }
            else if ((uint32_t)(now_ms - m->wait_ms) >= ENCDIR_FEEDBACK_WAIT_MS)
            {
                m->feedback_timeout = 1U;
            }
            break;

        case ENCDIR_BASELINE:
            if (!fresh)
            {
                m->state = ENCDIR_WAIT_FEEDBACK;
                m->wait_ms = now_ms;
                break;
            }
            changed = counts_changed(counts, m->last_count);
            for (uint32_t i = 0U; i < ENCDIR_WHEELS; ++i) { m->last_count[i] = counts[i]; }
            if (changed)
            {
                m->state_ms = now_ms; /* 还在动, 等静止再取基准 */
                break;
            }
            if ((uint32_t)(now_ms - m->state_ms) >= ENCDIR_STABLE_MS)
            {
                for (uint32_t i = 0U; i < ENCDIR_WHEELS; ++i) { m->baseline[i] = counts[i]; }
                clear_observations(m);
                m->state = ENCDIR_MEASURE;
                m->state_ms = now_ms;
            }
            break;

        case ENCDIR_MEASURE:
            if (!fresh)
            {
                break; /* 保留基准, UART 抖动后继续 */
            }
            changed = counts_changed(counts, m->last_count);
            if (changed)
            {
                m->state_ms = now_ms;
            }
            for (uint32_t i = 0U; i < ENCDIR_WHEELS; ++i)
            {
                int32_t d = diff_clamped(counts[i], m->baseline[i]);
                int8_t  dir;

                m->last_count[i] = counts[i];
                m->delta[i] = d;
                if ((d >= ENCDIR_MOVE_COUNTS) || (d <= -ENCDIR_MOVE_COUNTS))
                {
                    dir = (int8_t)((d > 0) ? 1 : -1);
                    if ((m->raw_dir[i] != 0) && (m->raw_dir[i] != dir))
                    {
                        m->mixed[i] = 1U;
                    }
                    m->raw_dir[i] = dir;
                    m->observed_mask |= (uint8_t)(1U << i);
                }
            }
            if ((m->observed_mask != 0U) && (changed == 0U) &&
                ((uint32_t)(now_ms - m->state_ms) >= ENCDIR_STILL_MS))
            {
                m->result_ready = 1U;
                m->state = ENCDIR_RESULT;
                m->state_ms = now_ms;
                return 1U;
            }
            break;

        case ENCDIR_RESULT:
            if (counts_changed(counts, m->last_count))
            {
                m->state_ms = now_ms;
            }
            for (uint32_t i = 0U; i < ENCDIR_WHEELS; ++i) { m->last_count[i] = counts[i]; }
            if ((uint32_t)(now_ms - m->state_ms) >= ENCDIR_REARM_MS)
            {
                clear_observations(m);
                m->state = ENCDIR_BASELINE;
                m->state_ms = now_ms;
            }
            break;

        default:
            m->state = ENCDIR_WAIT_FEEDBACK;
            m->wait_ms = now_ms;
            break;
    }

    return 0U;
}

EncDir_Verdict_e EncDir_VerdictFor(const EncDir_Monitor *m, uint8_t logical)
{
    uint8_t ch;
    int8_t  raw;
    int8_t  effective;

    if ((m == 0) || (logical >= ENCDIR_WHEELS))
    {
        return ENCDIR_WHEEL_NOT_MOVED;
    }

    ch = m->wheel_map[logical];
    if (ch >= ENCDIR_WHEELS)
    {
        return ENCDIR_WHEEL_NOT_MOVED;
    }
    if ((m->observed_mask & (uint8_t)(1U << ch)) == 0U)
    {
        return ENCDIR_WHEEL_NOT_MOVED;
    }
    if (m->mixed[ch] != 0U)
    {
        return ENCDIR_WHEEL_BOTH_DIR;
    }

    raw = m->raw_dir[ch];
    effective = (int8_t)(((m->invert_mask >> logical) & 0x01U) ? -raw : raw);
    return (effective > 0) ? ENCDIR_WHEEL_PASS : ENCDIR_WHEEL_NEEDS_INVERT;
}

uint8_t EncDir_SuggestedMask(const EncDir_Monitor *m)
{
    uint8_t mask;

    if (m == 0)
    {
        return 0U;
    }

    mask = m->invert_mask;
    for (uint8_t logical = 0U; logical < ENCDIR_WHEELS; ++logical)
    {
        uint8_t ch = m->wheel_map[logical];
        if (ch >= ENCDIR_WHEELS) { continue; }
        if ((m->observed_mask & (uint8_t)(1U << ch)) == 0U) { continue; }
        if (m->mixed[ch] != 0U) { continue; }

        /* 前进时原始计数减小 -> 该逻辑轮需要反馈取反; 与当前 mask 无关。 */
        if (m->raw_dir[ch] < 0)
        {
            mask |= (uint8_t)(1U << logical);
        }
        else
        {
            mask &= (uint8_t)~(1U << logical);
        }
    }
    return mask;
}
