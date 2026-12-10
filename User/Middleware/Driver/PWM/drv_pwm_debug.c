#include "drv_pwm_debug.h"
#include <stddef.h>

uint8_t PWM_Debug_Init(PWM_DebugObject *test, TIM_HandleTypeDef *timer, uint32_t channel,
                      const char *name, uint32_t freq_hz, uint16_t duty_permille,
                      void (*print)(const char *, ...))
{
    uint8_t ret;
    if (test == NULL) { return 1U; }
    ret = PWM_Channel_Init(&test->channel, timer, channel, name, freq_hz, duty_permille);
    if (ret == 0U && print != NULL) {
        print("[pwm] configured hz=%lu duty=%u/1000; verify pin with scope\r\n",
              (unsigned long)freq_hz, (unsigned)duty_permille);
    }
    return ret;
}
