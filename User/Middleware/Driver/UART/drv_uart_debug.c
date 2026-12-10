#include "drv_uart_debug.h"

#include <stddef.h>
#include <string.h>
#include "main.h"

static UART_DebugObject *s_echo_owner;

static uint32_t uart_debug_irq_lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void uart_debug_irq_unlock(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static void UART_Debug_RxCallback(UART_PortObject *port, uint8_t *data, uint16_t size)
{
    UART_DebugObject *test = s_echo_owner;
    uint32_t primask;
    uint16_t copy_size;

    if (test == NULL || test->port != port || test->active == 0U ||
        test->mode != UART_DEBUG_ECHO)
        return;

    primask = uart_debug_irq_lock();
    if (test->mailbox_ready != 0U)
        test->rx_overflow_count++;
    else
    {
        copy_size = size;
        if (copy_size > UART_DEBUG_ECHO_MAX)
        {
            copy_size = UART_DEBUG_ECHO_MAX;
            test->rx_overflow_count++;
        }
        if (copy_size != 0U)
            memcpy(test->mailbox, data, copy_size);
        test->mailbox_size = copy_size;
        test->mailbox_ready = 1U;
    }
    uart_debug_irq_unlock(primask);
}

void UART_Debug_Init(UART_DebugObject *test, UART_PortObject *port,
                     UART_DebugMode mode, const char *message,
                     uint32_t period_ms, uint32_t now)
{
    uint16_t length = 0U;

    if (test == NULL || port == NULL ||
        (mode != UART_DEBUG_SEND && mode != UART_DEBUG_ECHO))
        return;

    memset(test, 0, sizeof(*test));
    test->port = port;
    test->mode = mode;
    test->period_ms = period_ms;
    test->next_run = now;
    if (message != NULL)
    {
        while (length < UART_DEBUG_MESSAGE_MAX && message[length] != '\0')
            length++;
        memcpy(test->message, message, length);
        test->message_size = length;
    }

    if (mode == UART_DEBUG_ECHO)
    {
        uint32_t primask = uart_debug_irq_lock();
        if (s_echo_owner != NULL)
        {
            uart_debug_irq_unlock(primask);
            test->port = NULL;
            return;
        }
        test->saved_on_rx = port->on_rx;
        s_echo_owner = test;
        test->active = 1U;
        port->on_rx = UART_Debug_RxCallback;
        uart_debug_irq_unlock(primask);
    }
    else
    {
        test->active = 1U;
    }
}

void UART_Debug_Run(UART_DebugObject *test, uint32_t now)
{
    uint8_t echo_data[UART_DEBUG_ECHO_MAX];
    uint16_t echo_size = 0U;
    uint8_t should_send = 0U;
    uint32_t primask;

    if (test == NULL || test->active == 0U || test->port == NULL)
        return;

    primask = uart_debug_irq_lock();
    if (test->mode == UART_DEBUG_ECHO && test->mailbox_ready != 0U)
    {
        echo_size = test->mailbox_size;
        if (echo_size != 0U)
            memcpy(echo_data, test->mailbox, echo_size);
        test->mailbox_ready = 0U;
        test->mailbox_size = 0U;
    }
    if ((int32_t)(now - test->next_run) >= 0)
    {
        should_send = 1U;
        test->next_run = now + test->period_ms;
    }
    uart_debug_irq_unlock(primask);

    if (echo_size != 0U)
    {
        if (UART_Port_TxBusy(test->port) != 0U ||
            UART_Port_Send(test->port, echo_data, echo_size) == 0U)
            test->tx_failure_count++;
    }
    else if (should_send != 0U && test->mode == UART_DEBUG_SEND &&
             test->message_size != 0U)
    {
        if (UART_Port_TxBusy(test->port) != 0U ||
            UART_Port_Send(test->port, test->message, test->message_size) == 0U)
            test->tx_failure_count++;
    }
}

void UART_Debug_Stop(UART_DebugObject *test)
{
    uint32_t primask;

    if (test == NULL)
        return;
    primask = uart_debug_irq_lock();
    if (test->active != 0U && test->mode == UART_DEBUG_ECHO &&
        s_echo_owner == test)
    {
        if (test->port != NULL && test->port->on_rx == UART_Debug_RxCallback)
            test->port->on_rx = test->saved_on_rx;
        s_echo_owner = NULL;
    }
    test->active = 0U;
    test->mailbox_ready = 0U;
    test->mailbox_size = 0U;
    uart_debug_irq_unlock(primask);
}
