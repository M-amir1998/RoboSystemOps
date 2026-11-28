#include "rso_proto/wire.h"

#include <string.h>

#include "rso_proto/crc32c.h"

void rso_decoder_init(rso_decoder_t *d)
{
    if (d == NULL) {
        return;
    }
    memset(d, 0, sizeof *d);
}

void rso_decoder_reset(rso_decoder_t *d)
{
    if (d != NULL) {
        d->len = 0u;
        d->discarding = false;
    }
}

static rso_dec_result_t validate(const uint8_t *pkt, size_t n, rso_packet_t *out,
                                 rso_decoder_stats_t *st)
{
    if (n < RSO_MIN_PACKET) {
        st->short_frames++;
        return RSO_DEC_ERR_SHORT;
    }
    const uint32_t crc_rx = rso_get_u32(&pkt[n - RSO_CRC_SIZE]);
    if (rso_crc32c(pkt, n - RSO_CRC_SIZE) != crc_rx) {
        st->crc_errors++;
        return RSO_DEC_ERR_CRC;
    }
    const size_t payload_len = pkt[4];
    if (payload_len > RSO_MAX_PAYLOAD || payload_len != n - RSO_MIN_PACKET) {
        st->length_errors++;
        return RSO_DEC_ERR_LENGTH;
    }
    if (pkt[0] != RSO_PROTO_VERSION) {
        st->version_errors++;
        return RSO_DEC_ERR_VERSION;
    }
    out->version = pkt[0];
    out->type = pkt[1];
    out->seq = rso_get_u16(&pkt[2]);
    out->len = (uint8_t)payload_len;
    memset(out->payload, 0, sizeof out->payload);
    memcpy(out->payload, &pkt[RSO_HEADER_SIZE], payload_len);
    st->packets++;
    return RSO_DEC_PACKET;
}

rso_dec_result_t rso_decoder_feed(rso_decoder_t *d, uint8_t byte, rso_packet_t *out)
{
    if (d == NULL || out == NULL) {
        return RSO_DEC_NONE;
    }
    d->stats.bytes++;
    if (byte != 0u) {
        if (d->discarding) {
            return RSO_DEC_NONE;
        }
        if (d->len >= sizeof d->buf) {
            d->discarding = true;
            d->len = 0u;
            d->stats.oversize++;
            return RSO_DEC_ERR_OVERSIZE;
        }
        d->buf[d->len++] = byte;
        return RSO_DEC_NONE;
    }
    /* Delimiter. */
    if (d->discarding) {
        d->discarding = false;
        return RSO_DEC_NONE;
    }
    if (d->len == 0u) {
        d->stats.empty_frames++;
        return RSO_DEC_NONE;
    }
    uint8_t pkt[RSO_MAX_PACKET];
    size_t n = 0u;
    const bool ok = rso_cobs_decode(d->buf, d->len, pkt, sizeof pkt, &n);
    d->len = 0u;
    if (!ok) {
        d->stats.cobs_errors++;
        return RSO_DEC_ERR_COBS;
    }
    return validate(pkt, n, out, &d->stats);
}

size_t rso_frame_encode(const rso_packet_t *p, uint8_t *out, size_t cap)
{
    if (p == NULL || out == NULL || p->len > RSO_MAX_PAYLOAD || p->version != RSO_PROTO_VERSION) {
        return 0u;
    }
    uint8_t pkt[RSO_MAX_PACKET];
    pkt[0] = p->version;
    pkt[1] = p->type;
    rso_put_u16(&pkt[2], p->seq);
    pkt[4] = p->len;
    memcpy(&pkt[RSO_HEADER_SIZE], p->payload, p->len);
    const size_t body = RSO_HEADER_SIZE + (size_t)p->len;
    rso_put_u32(&pkt[body], rso_crc32c(pkt, body));
    const size_t n = body + RSO_CRC_SIZE;
    if (cap < RSO_COBS_MAX_ENCODED(n) + 1u) {
        return 0u;
    }
    const size_t enc = rso_cobs_encode(pkt, n, out, cap - 1u);
    if (enc == 0u) {
        return 0u;
    }
    out[enc] = 0u;
    return enc + 1u;
}
