/* Consistent Overhead Byte Stuffing (Cheshire & Baker, 1999). The encoded form contains no 0x00
 * bytes, so 0x00 can delimit frames and a receiver can resynchronize at the next delimiter.
 * Overhead: at most ceil(n / 254) bytes (1 byte for every packet this protocol allows). */
#ifndef RSO_PROTO_COBS_H
#define RSO_PROTO_COBS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Maximum encoded size for an n-byte input (without the 0x00 delimiter). */
#define RSO_COBS_MAX_ENCODED(n) ((n) + ((n) / 254u) + 1u)

/* Encode `len` bytes into `out` (capacity `cap`). Returns the encoded length, or 0 if `cap` is
 * too small or a pointer is NULL. The 0x00 delimiter is NOT appended. */
size_t rso_cobs_encode(const uint8_t *in, size_t len, uint8_t *out, size_t cap);

/* Decode `len` bytes (no delimiter) into `out`. Returns false on malformed input (a zero byte, or a
 * code that runs past the end) or if `cap` is too small; `*out_len` is valid only on true. */
bool rso_cobs_decode(const uint8_t *in, size_t len, uint8_t *out, size_t cap, size_t *out_len);

#ifdef __cplusplus
}
#endif

#endif /* RSO_PROTO_COBS_H */
