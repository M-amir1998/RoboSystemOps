/* Quadrature encoder accumulation from a wrapping 16-bit hardware counter (e.g. ESP32 PCNT).
 *
 * Correctness requires |true ticks between two samples| < 32768. At the configured maximum wheel
 * speed (12 rad/s, 3200 ticks/rev) that is ~31 ticks per 5 ms sample, a margin of >1000x.
 * `position` wraps modulo 2^32; consumers difference it with rso_wrap_diff_u32(). */
#ifndef RSO_FW_ENCODER_H
#define RSO_FW_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t last_raw;
    uint32_t position; /* accumulated forward-positive ticks, wraps modulo 2^32 */
    int8_t polarity;   /* +1 or -1: maps hardware count direction to "drives forward" */
    bool initialized;
} rso_encoder_t;

/* Returns false (and leaves `e` disabled) if polarity is not +1 or -1. */
bool rso_encoder_init(rso_encoder_t *e, int8_t polarity);

/* Feed a raw counter sample; returns the signed forward-positive delta since the previous sample.
 * The first sample after init only establishes the reference and returns 0. */
int32_t rso_encoder_update(rso_encoder_t *e, uint16_t raw);

#ifdef __cplusplus
}
#endif

#endif /* RSO_FW_ENCODER_H */
