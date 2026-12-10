#ifndef DRV_TIM_DEBUG_H
#define DRV_TIM_DEBUG_H

#include "drv_tim.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Static lifetime, one initialization on an unowned timer. */
typedef struct {
    TIM_TimerObject timer;
    void (*print)(const char *fmt, ...);
    uint32_t reported_irqs;
    uint32_t report_ms;
    uint32_t last_report;
    uint8_t ready;
} TIM_DebugObject;

/* on_tick runs in IRQ context: LED toggle is OK, serial printing is not.
 * print is optional and only called by the foreground Run task. */
uint8_t TIM_Debug_Init(TIM_DebugObject *test, TIM_HandleTypeDef *timer,
                      const char *name, uint32_t period_us, uint32_t report_ms,
                      TIM_TimerCallback_t on_tick, void (*print)(const char *, ...), uint32_t now);
void TIM_Debug_Run(TIM_DebugObject *test);

#ifdef __cplusplus
}
#endif
#endif
