/*
 * btdbg_proto.h - L2 帧编解码 + 内部契约 (仅被 btdbg_core.c 包含; 不外泄给业务层)
 *
 * 定义 L1/L2 编解码原语与大端读写, 供核心实现与离线导出器复用 (零 STM32 依赖).
 * 真值源: docs/protocol-v1.3.md
 */
#ifndef BTDBG_PROTO_H
#define BTDBG_PROTO_H

#include <stddef.h>
#include <stdint.h>
#include "btdbg_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/* L1 线缆缓冲上限: COBS 最坏膨胀 = n + n/254 + 1, 再加结尾 0x00 */
#define BTDBG_WIRE_MAX  (BTDBG_MAX_FRAME + BTDBG_MAX_FRAME / 254u + 2u)

/* ---- 大端读写 (BE, 线上字节序) ---- */
void     btdbg_put_u16(uint8_t *p, uint16_t v);
void     btdbg_put_u32(uint8_t *p, uint32_t v);
void     btdbg_put_f32(uint8_t *p, float f);
uint16_t btdbg_get_u16(const uint8_t *p);
uint32_t btdbg_get_u32(const uint8_t *p);
float    btdbg_get_f32(const uint8_t *p);

/*
 * L2 -> L1: 在 l2 尾部附加 CRC16_BE, 做 COBS 编码, 再补结尾 0x00.
 * 返回写入 out 的线缆字节数 (含 0x00); l2_len + 2 > BTDBG_MAX_FRAME 或越界返回 0.
 */
size_t btdbg_wire_encode(const uint8_t *l2, size_t l2_len, uint8_t *out, size_t out_cap);

#ifdef __cplusplus
}
#endif
#endif /* BTDBG_PROTO_H */
