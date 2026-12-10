/*
 * btdbg_cobs.c - COBS (Consistent Overhead Byte Stuffing) 编解码
 *
 * 线缆格式: COBS(payload || CRC16_BE) || 0x00
 * 编码输出不含 0x00, 以 0x00 作为帧分隔符; 解码输入不含分隔符.
 *
 * 带 out_cap 边界检查: 越界返回 0 (失败).
 * 编码成功返回写入 out 的字节数 (不含结尾分隔符); 解码成功返回写入 out 的字节数.
 *
 * 零 STM32 依赖 (C99).
 */
#include "btdbg_cobs.h"

size_t btdbg_cobs_encode(const uint8_t *in, size_t n, uint8_t *out, size_t out_cap)
{
    size_t r = 0, code_pos = 0, w = 1;
    uint8_t code = 1;

    if (out_cap == 0) return 0;

    while (r < n) {
        if (in[r] == 0) {
            out[code_pos] = code;            /* 不变量: code_pos < out_cap */
            code = 1;
            if (w >= out_cap) return 0;
            code_pos = w++;
        } else {
            if (w >= out_cap) return 0;
            out[w++] = in[r];
            if (++code == 0xFF) {
                out[code_pos] = code;
                code = 1;
                if (w >= out_cap) return 0;
                code_pos = w++;
            }
        }
        r++;
    }
    if (code_pos >= out_cap) return 0;
    out[code_pos] = code;
    return w;
}

size_t btdbg_cobs_decode(const uint8_t *in, size_t n, uint8_t *out, size_t out_cap)
{
    size_t r = 0, w = 0;
    while (r < n) {
        uint8_t code = in[r++];
        if (code == 0) return 0;             /* 分隔符不应出现在输入中 */
        for (uint8_t i = 1; i < code; i++) {
            if (r >= n || in[r] == 0) return 0;
            if (w >= out_cap) return 0;
            out[w++] = in[r++];
        }
        if (code != 0xFF && r < n) {
            if (w >= out_cap) return 0;
            out[w++] = 0;
        }
    }
    return w;
}
