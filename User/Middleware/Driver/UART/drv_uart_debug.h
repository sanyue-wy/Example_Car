#ifndef DRV_UART_DEBUG_H
#define DRV_UART_DEBUG_H

#include <stdint.h>
#include "drv_uart.h"

#ifdef __cplusplus
extern "C" {
#endif

#define UART_DEBUG_MESSAGE_MAX 96U
#define UART_DEBUG_ECHO_MAX    64U

typedef enum
{
    UART_DEBUG_SEND = 0,
    UART_DEBUG_ECHO = 1
} UART_DebugMode;

typedef struct
{
    UART_PortObject *port;
    UART_RxCallback_t saved_on_rx;
    UART_DebugMode mode;
    uint8_t message[UART_DEBUG_MESSAGE_MAX];
    uint16_t message_size;
    uint32_t period_ms;
    uint32_t next_run;
    volatile uint8_t active;
    volatile uint8_t mailbox_ready;
    volatile uint16_t mailbox_size;
    uint8_t mailbox[UART_DEBUG_ECHO_MAX];
    uint32_t rx_overflow_count;
    uint32_t tx_failure_count;
} UART_DebugObject;

/* Echo mode temporarily owns this port's RX callback. Because the driver callback
 * has no user context, only one active echo object may own a port at a time. */
void UART_Debug_Init(UART_DebugObject *test, UART_PortObject *port,
                     UART_DebugMode mode, const char *message,
                     uint32_t period_ms, uint32_t now);
void UART_Debug_Run(UART_DebugObject *test, uint32_t now);
void UART_Debug_Stop(UART_DebugObject *test);

#ifdef __cplusplus
}
#endif

#endif /* DRV_UART_DEBUG_H */
