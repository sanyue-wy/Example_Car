#include "drv_encoder_debug.h"
#include <stddef.h>

uint8_t Encoder_Debug_Init(Encoder_DebugObject *test, TIM_HandleTypeDef *timer,
                          const char *name, uint32_t counts_per_rev, uint8_t invert,
                          uint32_t report_ms, void (*print)(const char *, ...), uint32_t now)
{
    uint8_t ret;
    if (test == NULL || report_ms == 0U) { return 1U; }
    test->ready = 0U;
    test->print = print;
    test->report_ms = report_ms;
    test->last_report = now;
    ret = ENCODER_Init(&test->encoder, timer, name, counts_per_rev, invert);
    if (ret == 0U) { test->ready = 1U; }
    return ret;
}

void Encoder_Debug_Sample(Encoder_DebugObject *test)
{
    if (test != NULL && test->ready) { ENCODER_Update(&test->encoder); }
}

void Encoder_Debug_Run(Encoder_DebugObject *test, uint32_t now)
{
    uint32_t raw, primask;
    int32_t total, delta;
    if (test == NULL || !test->ready || test->print == NULL ||
        (uint32_t)(now - test->last_report) < test->report_ms) { return; }
    test->last_report = now;
    /* Snapshot only: sampling owns Update. Never hold interrupts off during printing. */
    primask = __get_PRIMASK();
    __disable_irq();
    raw = test->encoder.raw_count;
    total = test->encoder.total_count;
    delta = test->encoder.delta;
    __set_PRIMASK(primask);
    test->print("[enc] raw=%lu count=%ld sample_delta=%ld\r\n",
                (unsigned long)raw, (long)total, (long)delta);
}
