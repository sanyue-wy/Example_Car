#include "drv_tim_debug.h"
#include <stddef.h>

uint8_t TIM_Debug_Init(TIM_DebugObject *test, TIM_HandleTypeDef *timer,
                      const char *name, uint32_t period_us, uint32_t report_ms,
                      TIM_TimerCallback_t on_tick, void (*print)(const char *, ...), uint32_t now)
{
    uint8_t ret;
    if (test == NULL) { return 1U; }
    test->ready = 0U;
    test->print = print;
    test->reported_irqs = 0U;
    test->report_ms = report_ms;
    test->last_report = now;
    if (report_ms == 0U) { return 1U; }
    ret = TIM_Timer_Init(&test->timer, timer, name, period_us, on_tick);
    if (ret == 0U) { test->ready = 1U; }
    return ret;
}

void TIM_Debug_Run(TIM_DebugObject *test)
{
    uint32_t count;
    if (test == NULL || !test->ready || test->print == NULL || test->report_ms == 0U) { return; }
    count = TIM_Timer_GetIrqCount(&test->timer);
    if ((uint32_t)(SysTime_GetMs() - test->last_report) < test->report_ms ||
        count == test->reported_irqs) { return; }
    test->last_report = SysTime_GetMs();
    test->reported_irqs = count;
    /* Coalesce events if foreground was delayed; no unbounded print catch-up. */
    test->print("[tim] irq=%lu period_us=%lu\r\n", (unsigned long)count,
                (unsigned long)test->timer.period_us);
}
