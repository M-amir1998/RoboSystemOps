/* Bounded transmit byte queue. Frames are enqueued whole or not at all, so a full queue drops
 * complete frames (counted) and never puts a partial frame on the wire. */
#ifndef RSO_FW_TXQ_H
#define RSO_FW_TXQ_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RSO_TXQ_CAPACITY 512u

typedef struct {
    uint8_t buf[RSO_TXQ_CAPACITY];
    size_t head; /* next byte to send */
    size_t len;  /* bytes queued */
    uint32_t dropped_frames;
} rso_txq_t;

void rso_txq_init(rso_txq_t *q);
/* Enqueue a whole frame; returns false (and counts a drop) if it does not fit. */
bool rso_txq_push(rso_txq_t *q, const uint8_t *frame, size_t len);
/* Contiguous readable span starting at the head (may be shorter than len near the wrap). */
size_t rso_txq_peek(const rso_txq_t *q, const uint8_t **data);
void rso_txq_consume(rso_txq_t *q, size_t n);

#ifdef __cplusplus
}
#endif

#endif /* RSO_FW_TXQ_H */
