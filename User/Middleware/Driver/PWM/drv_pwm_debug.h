#ifndef DRV_PWM_DEBUG_H
#define DRV_PWM_DEBUG_H

#include "drv_pwm.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Static lifetime. Hardware keeps producing the configured waveform; no Run needed.
 * Channel/timer must be unowned. Init STARTS OUTPUT: isolate actuators first.
 * Subsequent manual changes use PWM_Channel_SetDuty/SetPulse(&test.channel, ...). */
typedef struct {
    PWM_ChannelObject channel;
} PWM_DebugObject;

uint8_t PWM_Debug_Init(PWM_DebugObject *test, TIM_HandleTypeDef *timer, uint32_t channel,
                      const char *name, uint32_t freq_hz, uint16_t duty_permille,
                      void (*print)(const char *, ...));

#ifdef __cplusplus
}
#endif
#endif
