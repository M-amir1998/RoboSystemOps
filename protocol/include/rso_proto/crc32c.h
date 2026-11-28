/* CRC-32C (Castagnoli): poly 0x1EDC6F41 (reflected 0x82F63B78), init 0xFFFFFFFF, reflected
 * input/output, xorout 0xFFFFFFFF. Check value: crc32c("123456789") == 0xE3069283.
 * Detects accidental corruption only; it is not a cryptographic integrity check. */
#ifndef RSO_PROTO_CRC32C_H
#define RSO_PROTO_CRC32C_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

uint32_t rso_crc32c(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* RSO_PROTO_CRC32C_H */
