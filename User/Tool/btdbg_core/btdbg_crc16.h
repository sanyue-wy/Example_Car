/* btdbg_crc16.h - CRC-16/IBM-3740 (poly 0x1021, init 0xFFFF, BE 附加) (Wave 0 占位) */
#ifndef BTDBG_CRC16_H
#define BTDBG_CRC16_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
uint16_t btdbg_crc16(const uint8_t *d, size_t n);
#ifdef __cplusplus
}
#endif
#endif /* BTDBG_CRC16_H */
