#include "rso_fw/txq.h"

#include <string.h>

void rso_txq_init(rso_txq_t *q)
{
    if (q != NULL) {
        memset(q, 0, sizeof *q);
    }
}

bool rso_txq_push(rso_txq_t *q, const uint8_t *frame, size_t len)
{
    if (q == NULL || frame == NULL) {
        return false;
    }
    if (len > RSO_TXQ_CAPACITY - q->len) {
        q->dropped_frames++;
        return false;
    }
    size_t tail = (q->head + q->len) % RSO_TXQ_CAPACITY;
    for (size_t i = 0; i < len; ++i) {
        q->buf[tail] = frame[i];
        tail = (tail + 1u) % RSO_TXQ_CAPACITY;
    }
    q->len += len;
    return true;
}

size_t rso_txq_peek(const rso_txq_t *q, const uint8_t **data)
{
    if (q == NULL || data == NULL || q->len == 0u) {
        return 0u;
    }
    *data = &q->buf[q->head];
    const size_t to_end = RSO_TXQ_CAPACITY - q->head;
    return (q->len < to_end) ? q->len : to_end;
}

void rso_txq_consume(rso_txq_t *q, size_t n)
{
    if (q == NULL) {
        return;
    }
    if (n > q->len) {
        n = q->len;
    }
    q->head = (q->head + n) % RSO_TXQ_CAPACITY;
    q->len -= n;
}
