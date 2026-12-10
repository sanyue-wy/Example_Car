#include "debug_serial_gate.h"

void SerialGate_Reset(SerialGate *gate)
{
    if (gate == 0) { return; }
    gate->head = 0U;
    gate->tail = 0U;
    gate->overflow = 0U;
    gate->abort_latched = 0U;
    gate->token_seen = 0U;
}

void SerialGate_Push(SerialGate *gate, const uint8_t *data, uint16_t size)
{
    if ((gate == 0) || (data == 0) || (size == 0U))
    {
        SerialGate_SetAbort(gate);
        return;
    }

    for (uint16_t i = 0U; i < size; ++i)
    {
        uint8_t head = gate->head;
        uint8_t next = (uint8_t)((head + 1U) & SG_MASK);

        if (next == gate->tail)
        {
            gate->overflow = 1U;
            return;
        }
        gate->data[head] = data[i];
        gate->head = next;
    }
}

void SerialGate_SetAbort(SerialGate *gate)
{
    if (gate != 0)
    {
        gate->abort_latched = 1U;
    }
}

uint8_t SerialGate_Aborted(const SerialGate *gate)
{
    return (gate == 0) ? 1U : gate->abort_latched;
}

uint8_t SerialGate_Poll(SerialGate *gate, uint8_t allow_start, uint8_t allow_rearm)
{
    uint8_t events = 0U;

    if (gate == 0) { return SG_EVENT_ABORT; }

    /* 丢字节同样不可信: 宁可中止一次自检, 也不要带着未知输入继续动作 */
    if (gate->overflow != 0U)
    {
        gate->abort_latched = 1U;
    }

    while (gate->tail != gate->head)
    {
        uint8_t tail = gate->tail;
        uint8_t byte = gate->data[tail];
        gate->tail = (uint8_t)((tail + 1U) & SG_MASK);

        if (byte == (uint8_t)'G')
        {
            /* 令牌第一字节: 单键连发/杂散字节不会自己凑成 GO */
            gate->token_seen = 1U;
        }
        else if (byte == (uint8_t)'O')
        {
            if (gate->token_seen != 0U)
            {
                gate->token_seen = 0U;
                /* 未武装时收到完整令牌只当作无意义的提前输入, 不启动也不中止 */
                if (allow_start != 0U) { events |= SG_EVENT_START; }
            }
            else
            {
                /* 没有前置 G 的 O 属于非法输入, 按中止处理而不是静默忽略 */
                gate->abort_latched = 1U;
                events |= SG_EVENT_ABORT;
            }
        }
        else if (byte == (uint8_t)'R')
        {
            if (allow_rearm != 0U) { events |= SG_EVENT_REARM; }
        }
        else if ((byte == (uint8_t)'\r') || (byte == (uint8_t)'\n') ||
                 (byte == (uint8_t)' ')  || (byte == 0U))
        {
            /* 行结束符/空白忽略 */
        }
        else
        {
            gate->abort_latched = 1U;
            events |= SG_EVENT_ABORT;
        }
    }

    if (gate->abort_latched != 0U) { events |= SG_EVENT_ABORT; }
    return events;
}
