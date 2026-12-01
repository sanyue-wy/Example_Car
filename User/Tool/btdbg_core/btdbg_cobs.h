/* btdbg_cobs.h - COBS 编解码 (Wave 0 占位, Teammate-1 实现) */
#ifndef BTDBG_COBS_H
#define BTDBG_COBS_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
size_t btdbg_cobs_encode(const uint8_t *in, size_t n, uint8_t *out, size_t out_cap);
size_t btdbg_cobs_decode(const uint8_t *in, size_t n, uint8_t *out, size_t out_cap);
#ifdef __cplusplus
}
#endif
#endif /* BTDBG_COBS_H */
