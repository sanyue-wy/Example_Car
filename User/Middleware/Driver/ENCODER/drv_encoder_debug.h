#ifndef DRV_ENCODER_DEBUG_H
#define DRV_ENCODER_DEBUG_H

#include "drv_encoder.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Static lifetime. Init once, with an otherwise unowned timer. No APP/UART dependency. */
typedef struct {
    ENCODER_Object encoder;
    void (*print)(const char *fmt, ...); /* foreground only; optional */
    uint32_t report_ms;
    uint32_t last_report;
    uint8_t ready;
} Encoder_DebugObject;

uint8_t Encoder_Debug_Init(Encoder_DebugObject *test, TIM_HandleTypeDef *timer,
                          const char *name, uint32_t counts_per_rev, uint8_t invert,
                          uint32_t report_ms, void (*print)(const char *, ...), uint32_t now);
/* Call from exactly one fixed-period task, NOT also from Run. */
void Encoder_Debug_Sample(Encoder_DebugObject *test);
void Encoder_Debug_Run(Encoder_DebugObject *test, uint32_t now);

#ifdef __cplusplus
}
#endif
#endif
