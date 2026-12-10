/*
 * btdbg_crc16.c - CRC-16/IBM-3740 (aka CRC-16/CCITT-FALSE)
 *   poly = 0x1021, init = 0xFFFF, refin/refout = false, xorout = 0x0000
 *   线上以大端 (BE) 附加于 L2 帧尾部.
 *
 * 零 STM32 依赖 (C99).
 */
#include "btdbg_crc16.h"

uint16_t btdbg_crc16(const uint8_t *d, size_t n)
{
    uint16_t c = 0xFFFFu;
    while (n--) {
        c ^= (uint16_t)((uint16_t)(*d++) << 8);
        for (int i = 0; i < 8; i++)
            c = (c & 0x8000u) ? (uint16_t)((c << 1) ^ 0x1021u) : (uint16_t)(c << 1);
    }
    return c;
}
