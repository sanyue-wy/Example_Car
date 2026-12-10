#include "debug_config.h"
#include "debug.h"

#if DEBUG_DRIVER_LAYER

#include "drv_tim_debug.h"
#include "drv_pwm_debug.h"
#include "drv_encoder_debug.h"
#include "drv_uart_debug.h"
#include "app_log.h"
#include "main.h"
#include "tim.h"
#include "usart.h"

#define DBG AppLog_Printf

#if tim_debug
static TIM_DebugObject s_tim_test;
#elif pwm_debug
static PWM_DebugObject s_pwm_test;
#elif encoder_debug
static Encoder_DebugObject s_encoder_test;
#else
static UART_DebugObject s_uart_test;
#endif
static uint8_t s_initialized;

#if tim_debug
static void TIM_TestToggle(TIM_TimerObject *timer)
{
    (void)timer;
    HAL_GPIO_TogglePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin);
}
#endif

void debug_init(void)
{
    uint8_t ret = 0U;
    uint32_t now = HAL_GetTick();
    if (s_initialized) { return; }
    s_initialized = 1U;

#if tim_debug
    /* Standalone mode owns TIM4; Task_IT_Init is intentionally not called. */
    ret = TIM_Debug_Init(&s_tim_test, &htim4, "TIM4_TEST", 500000U, 1000U,
                         TIM_TestToggle, DBG, now);
#elif pwm_debug
    /* TIM3_CH2/PA7 only: servo is TIM3_CH1; default duty remains zero. */
    ret = PWM_Debug_Init(&s_pwm_test, &htim3, TIM_CHANNEL_2, "TIM3_CH2_TEST",
                         50U, 0U, DBG);
#elif encoder_debug
    /* TIM2 has no application owner in this isolated firmware. */
    ret = Encoder_Debug_Init(&s_encoder_test, &htim2, "TIM2_ENC_TEST",
                             4532U, 0U, 200U, DBG, now);
#elif uart_debug
#if (DRIVER_DEBUG_BUILD == 4)
    UART_Debug_Init(&s_uart_test, &uart1_port, UART_DEBUG_ECHO, NULL, 0U, now);
#else
    UART_Debug_Init(&s_uart_test, &uart1_port, UART_DEBUG_SEND, "UART TEST\r\n", 1000U, now);
#endif
#endif
    if (ret != 0U) { DBG("[driver-test] init failed: %u\r\n", (unsigned)ret); }
}

void debug_run(void)
{
#if (uart_debug || encoder_debug)
    uint32_t now = HAL_GetTick();
#endif
#if encoder_debug
    static uint32_t last_sample;
    if ((uint32_t)(now - last_sample) >= 5U) {
        last_sample = now;
        Encoder_Debug_Sample(&s_encoder_test);
    }
    Encoder_Debug_Run(&s_encoder_test, now);
#elif uart_debug
    UART_Debug_Run(&s_uart_test, now);
#elif tim_debug
    TIM_Debug_Run(&s_tim_test);
#endif
}

void Debug_ControlTick(void)
{
    /* Isolated driver tests intentionally do not run actuator control loops. */
}

#endif /* DEBUG_DRIVER_LAYER */
