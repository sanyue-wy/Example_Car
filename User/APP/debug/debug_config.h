/*
 * @file debug_config.h
 * @brief 日常调试通道与底层驱动自检开关。
 */
#ifndef __DEBUG_CONFIG_H__
#define __DEBUG_CONFIG_H__

#include "app.h" /* RUN_MODE / RUN_MATCH */

/* 日常控制台仅由 Debug CMake preset 显式开启；硬件默认不开放动作串口。 */
#ifndef bench_debug
#define bench_debug 0
#endif

/* 可选底层自检，使用专用 DRIVER_DEBUG preset。 */
#ifndef tim_debug
#define tim_debug 0
#endif
#ifndef pwm_debug
#define pwm_debug 0
#endif
#ifndef uart_debug
#define uart_debug 0
#endif
#ifndef encoder_debug
#define encoder_debug 0
#endif

/* 蓝牙远程调试独立 opt-in：USART1 此时仅使用二进制协议。 */
#ifndef DEBUG_VISION_ENABLE
#define DEBUG_VISION_ENABLE 0
#endif

#if defined(DRIVER_DEBUG_BUILD)
#undef tim_debug
#undef pwm_debug
#undef encoder_debug
#undef uart_debug
#if DRIVER_DEBUG_BUILD == 1
#define tim_debug 1
#elif DRIVER_DEBUG_BUILD == 2
#define pwm_debug 1
#elif DRIVER_DEBUG_BUILD == 3
#define encoder_debug 1
#elif (DRIVER_DEBUG_BUILD == 4) || (DRIVER_DEBUG_BUILD == 5)
#define uart_debug 1
#else
#error "DRIVER_DEBUG_BUILD must be 1=TIM, 2=PWM, 3=ENCODER, 4=UART echo, 5=UART send"
#endif
#endif

#define DEBUG_DRIVER_LAYER (tim_debug || pwm_debug || uart_debug || encoder_debug)
#if (tim_debug + pwm_debug + encoder_debug + uart_debug) > 1
#error "Select only one low-level driver test"
#endif
#if DEBUG_DRIVER_LAYER && !defined(DRIVER_DEBUG_BUILD)
#error "Select the DRIVER_DEBUG CMake preset"
#endif
#if defined(DRIVER_DEBUG_BUILD) && !DEBUG_DRIVER_LAYER
#error "Invalid DRIVER_DEBUG_BUILD selection"
#endif
#if DEBUG_DRIVER_LAYER && ((bench_debug != 0) || (DEBUG_VISION_ENABLE != 0) || \
    (defined(BTDBG_BOARD_PROVISION) && BTDBG_BOARD_PROVISION) || \
    (defined(BTDBG_BOARD_RESET) && BTDBG_BOARD_RESET))
#error "Driver tests require exclusive resources; disable bench, vision, provision and reset"
#endif

#define DEBUG_LAYER_SUM (tim_debug + pwm_debug + encoder_debug + uart_debug + bench_debug)
#if DEBUG_LAYER_SUM > 1
#error "Select only one debug layer"
#endif

#if (RUN_MODE == RUN_MATCH) && (DEBUG_LAYER_SUM > 0)
#error "All debug layers must be disabled in RUN_MATCH"
#endif
#if (RUN_MODE == RUN_MATCH) && (DEBUG_VISION_ENABLE == 1)
#error "DEBUG_VISION_ENABLE must be 0 in RUN_MATCH"
#endif
#if (bench_debug == 1) && (DEBUG_VISION_ENABLE == 1)
#error "The ASCII bench console and Bluetooth binary protocol share USART1"
#endif
#if (bench_debug == 1) && \
    ((defined(BTDBG_BOARD_PROVISION) && BTDBG_BOARD_PROVISION) || \
     (defined(BTDBG_BOARD_RESET) && BTDBG_BOARD_RESET))
#error "Bench motion forbids board provisioning and factory reset"
#endif

#endif /* __DEBUG_CONFIG_H__ */
