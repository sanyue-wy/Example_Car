#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "drv_uart_debug.h"

static uint32_t irq_state;
static uint8_t busy, send_ok;
static unsigned sends;
static uint8_t last_data[UART_DEBUG_ECHO_MAX];
static uint16_t last_size;
uint32_t __get_PRIMASK(void) { return irq_state; }
void __disable_irq(void) { irq_state = 1U; }
void __set_PRIMASK(uint32_t value) { irq_state = value; }
uint8_t UART_Port_TxBusy(UART_PortObject *port) { (void)port; return busy; }
uint8_t UART_Port_Send(UART_PortObject *port, uint8_t *data, uint16_t size)
{
    (void)port;
    sends++;
    last_size = size;
    if (size <= sizeof(last_data)) memcpy(last_data, data, size);
    return send_ok;
}
static unsigned old_rx_calls;
static void old_rx(UART_PortObject *p, uint8_t *d, uint16_t n)
{ (void)p; (void)d; (void)n; old_rx_calls++; }

static void test_send_and_rollover(void)
{
    UART_PortObject p = { old_rx };
    UART_DebugObject t;
    UART_Debug_Init(&t, &p, UART_DEBUG_SEND, "abc", 10U, UINT32_MAX - 4U);
    UART_Debug_Run(&t, UINT32_MAX - 4U);
    assert(sends == 1U && last_size == 3U && memcmp(last_data, "abc", 3U) == 0);
    UART_Debug_Run(&t, 4U);
    assert(sends == 1U);
    UART_Debug_Run(&t, 5U);
    assert(sends == 2U);
    UART_Debug_Stop(&t);
    assert(t.active == 0U && p.on_rx == old_rx);
}
static void test_send_busy_failure(void)
{
    UART_PortObject p = { old_rx };
    UART_DebugObject t;
    UART_Debug_Init(&t, &p, UART_DEBUG_SEND, "x", 0U, 0U);
    busy = 1U;
    UART_Debug_Run(&t, 0U);
    assert(t.tx_failure_count == 1U && sends == 2U);
    busy = 0U; send_ok = 0U;
    UART_Debug_Run(&t, 1U);
    assert(t.tx_failure_count == 2U && sends == 3U);
    UART_Debug_Stop(&t);
    send_ok = 1U;
}
static void test_echo_lifetime_and_cleanup(void)
{
    UART_PortObject p = { old_rx };
    UART_DebugObject t;
    uint8_t source[] = { 0x31U, 0x00U, 0x7fU };
    UART_RxCallback_t installed;
    UART_Debug_Init(&t, &p, UART_DEBUG_ECHO, NULL, 100U, 0U);
    installed = p.on_rx;
    assert(installed != old_rx);
    installed(&p, source, sizeof(source));
    memset(source, 0, sizeof(source));
    UART_Debug_Run(&t, 0U);
    assert(sends == 4U && last_size == 3U);
    assert(last_data[0] == 0x31U && last_data[1] == 0x00U && last_data[2] == 0x7fU);
    UART_Debug_Stop(&t);
    assert(p.on_rx == old_rx);
    old_rx_calls = 0U;
    p.on_rx(&p, source, 1U);
    assert(old_rx_calls == 1U);
}
int main(void)
{
    test_send_and_rollover();
    test_send_busy_failure();
    test_echo_lifetime_and_cleanup();
    puts("driver_debug_uart: all tests passed");
    return 0;
}
