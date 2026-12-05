#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "debug_serial_gate.h"

static void push_str(SerialGate *g, const char *s)
{
    SerialGate_Push(g, (const uint8_t *)s, (uint16_t)strlen(s));
}

int main(void)
{
    SerialGate g;

    /* 行结束符不应被当成"意外输入"; 令牌是两字节 GO */
    SerialGate_Reset(&g);
    push_str(&g, "GO\r\n");
    assert(SerialGate_Poll(&g, 1U, 0U) == SG_EVENT_START);
    assert(SerialGate_Aborted(&g) == 0U);

    /* 单个 G 不再足以启动 */
    SerialGate_Reset(&g);
    push_str(&g, "G\r\n");
    assert(SerialGate_Poll(&g, 1U, 0U) == 0U);
    assert(SerialGate_Aborted(&g) == 0U);

    /* 未武装时的 GO 不应启动 */
    SerialGate_Reset(&g);
    push_str(&g, "GO");
    assert(SerialGate_Poll(&g, 0U, 0U) == 0U);

    /* 没有前置 G 的 O 属于非法输入, 按中止处理 */
    SerialGate_Reset(&g);
    push_str(&g, "O");
    assert((SerialGate_Poll(&g, 1U, 0U) & SG_EVENT_ABORT) != 0U);

    /* 其它字节立即中止并锁存 */
    SerialGate_Reset(&g);
    push_str(&g, "x");
    assert((SerialGate_Poll(&g, 1U, 0U) & SG_EVENT_ABORT) != 0U);
    assert(SerialGate_Aborted(&g) != 0U);
    assert((SerialGate_Poll(&g, 1U, 0U) & SG_EVENT_ABORT) != 0U);

    /* 中止锁存后, 后续的 G 也不能放行 */
    SerialGate_Reset(&g);
    push_str(&g, "x");
    assert((SerialGate_Poll(&g, 0U, 0U) & SG_EVENT_ABORT) != 0U);
    push_str(&g, "G");
    assert((SerialGate_Poll(&g, 1U, 0U) & SG_EVENT_ABORT) != 0U);

    /* R 只在终态有效 */
    SerialGate_Reset(&g);
    push_str(&g, "R");
    assert(SerialGate_Poll(&g, 1U, 0U) == 0U);
    SerialGate_Reset(&g);
    push_str(&g, "R");
    assert(SerialGate_Poll(&g, 0U, 1U) == SG_EVENT_REARM);

    /* 环形缓冲满/丢字节按中止处理 */
    SerialGate_Reset(&g);
    for (uint8_t i = 0U; i < SG_CAPACITY; ++i)
    {
        const uint8_t byte = (uint8_t)'\n';
        SerialGate_Push(&g, &byte, 1U);
    }
    assert((SerialGate_Poll(&g, 1U, 1U) & SG_EVENT_ABORT) != 0U);

    /* 回绕后仍能正确取到 G */
    SerialGate_Reset(&g);
    for (uint8_t i = 0U; i < (SG_CAPACITY - 1U); ++i)
    {
        const uint8_t nl = (uint8_t)'\n';
        SerialGate_Push(&g, &nl, 1U);
    }
    assert(SerialGate_Poll(&g, 1U, 1U) == 0U);
    push_str(&g, "\r\nGO");
    assert(SerialGate_Poll(&g, 1U, 1U) == SG_EVENT_START);

    /* 空指针不得崩溃, 且按中止处理 */
    assert(SerialGate_Poll(NULL, 1U, 1U) == SG_EVENT_ABORT);
    assert(SerialGate_Aborted(NULL) != 0U);

    puts("ALL PASS: serial start/abort gate");
    return 0;
}
