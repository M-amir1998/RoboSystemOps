/* RoboSystemOps wire protocol v1: packet layout, frame encoder and streaming decoder.
 *
 * Frame on the wire:  COBS( packet ) 0x00
 * Packet (all multi-byte fields little-endian):
 *   [0]      version      (RSO_PROTO_VERSION)
 *   [1]      msg_type
 *   [2..3]   seq          (u16, per-direction sender counter, wraps; see rso_seq_newer)
 *   [4]      payload_len  (0..RSO_MAX_PAYLOAD)
 *   [5..]    payload
 *   [last 4] CRC-32C over bytes [0, 5 + payload_len)
 *
 * The decoder consumes one byte at a time with fixed memory and constant work per byte. Bytes
 * after an oversize run are discarded until the next 0x00 (bounded resynchronization). */
#ifndef RSO_PROTO_WIRE_H
#define RSO_PROTO_WIRE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rso_proto/cobs.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RSO_PROTO_VERSION 1u
#define RSO_MAX_PAYLOAD 48u
#define RSO_HEADER_SIZE 5u
#define RSO_CRC_SIZE 4u
#define RSO_MIN_PACKET (RSO_HEADER_SIZE + RSO_CRC_SIZE)
#define RSO_MAX_PACKET (RSO_HEADER_SIZE + RSO_MAX_PAYLOAD + RSO_CRC_SIZE)
#define RSO_MAX_ENCODED RSO_COBS_MAX_ENCODED(RSO_MAX_PACKET)
#define RSO_MAX_FRAME (RSO_MAX_ENCODED + 1u) /* + 0x00 delimiter */

typedef struct {
    uint8_t version;
    uint8_t type;
    uint16_t seq;
    uint8_t len;
    uint8_t payload[RSO_MAX_PAYLOAD];
} rso_packet_t;

typedef enum {
    RSO_DEC_NONE = 0,     /* need more bytes (also: empty frame, end of discarded run) */
    RSO_DEC_PACKET,       /* *out holds a CRC-valid, length-consistent, version-1 packet */
    RSO_DEC_ERR_OVERSIZE, /* frame longer than RSO_MAX_ENCODED; discarding until 0x00 */
    RSO_DEC_ERR_COBS,     /* malformed stuffing */
    RSO_DEC_ERR_SHORT,    /* shorter than header + CRC */
    RSO_DEC_ERR_CRC,      /* checksum mismatch */
    RSO_DEC_ERR_LENGTH,   /* payload_len inconsistent with frame size or above maximum */
    RSO_DEC_ERR_VERSION   /* CRC-valid packet with an unsupported protocol version */
} rso_dec_result_t;

typedef struct {
    uint32_t bytes;
    uint32_t packets;
    uint32_t empty_frames;
    uint32_t oversize;
    uint32_t cobs_errors;
    uint32_t short_frames;
    uint32_t crc_errors;
    uint32_t length_errors;
    uint32_t version_errors;
} rso_decoder_stats_t;

typedef struct {
    uint8_t buf[RSO_MAX_ENCODED];
    size_t len;
    bool discarding;
    rso_decoder_stats_t stats;
} rso_decoder_t;

void rso_decoder_init(rso_decoder_t *d);
/* Drop any partial frame (e.g. on reconnect). Statistics are kept. */
void rso_decoder_reset(rso_decoder_t *d);
rso_dec_result_t rso_decoder_feed(rso_decoder_t *d, uint8_t byte, rso_packet_t *out);

/* Serialize `p` into a complete frame (COBS + delimiter). Returns the frame length, or 0 if
 * p->len exceeds RSO_MAX_PAYLOAD, p->version is not RSO_PROTO_VERSION, or `cap` is too small. */
size_t rso_frame_encode(const rso_packet_t *p, uint8_t *out, size_t cap);

/* RFC 1982 serial-number comparison for u16 sequence numbers: true when `a` is newer than `b`,
 * i.e. 0 < (a - b) mod 2^16 < 2^15. Equal values (duplicates) are not newer. */
static inline bool rso_seq_newer(uint16_t a, uint16_t b)
{
    const uint16_t d = (uint16_t)(a - b);
    return d != 0u && d < 0x8000u;
}

/* Little-endian field helpers (no unaligned access, no struct overlays). */
static inline void rso_put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}
static inline void rso_put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)(v >> 24);
}
static inline uint16_t rso_get_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8));
}
static inline uint32_t rso_get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
/* Two's-complement conversions with fully defined behaviour. */
static inline uint32_t rso_i32_to_u32(int32_t v)
{
    return (uint32_t)v;
}
static inline int32_t rso_u32_to_i32(uint32_t v)
{
    return (v <= 0x7FFFFFFFu) ? (int32_t)v : -(int32_t)(~v) - 1;
}
static inline uint16_t rso_i16_to_u16(int16_t v)
{
    return (uint16_t)v;
}
static inline int16_t rso_u16_to_i16(uint16_t v)
{
    /* Separate returns: a ?: expression would promote both int16_t branches to int and make the
     * conversion of the result implicit. */
    if (v <= 0x7FFFu) {
        return (int16_t)v;
    }
    const int32_t negative = (int32_t)v - 65536; /* in [-32768, -1] */
    return (int16_t)negative;
}

#ifdef __cplusplus
}
#endif

#endif /* RSO_PROTO_WIRE_H */
