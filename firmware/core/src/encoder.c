#include "rso_fw/encoder.h"

#include "rso_fw/rso_time.h"

#include <stddef.h>

bool rso_encoder_init(rso_encoder_t *e, int8_t polarity)
{
    if (e == NULL) {
        return false;
    }
    e->last_raw = 0u;
    e->position = 0u;
    e->initialized = false;
    if (polarity != 1 && polarity != -1) {
        e->polarity = 0; /* disabled: update() always returns 0 */
        return false;
    }
    e->polarity = polarity;
    return true;
}

int32_t rso_encoder_update(rso_encoder_t *e, uint16_t raw)
{
    if (e == NULL || e->polarity == 0) {
        return 0;
    }
    if (!e->initialized) {
        e->last_raw = raw;
        e->initialized = true;
        return 0;
    }
    int32_t delta = rso_wrap_diff_u16(raw, e->last_raw);
    e->last_raw = raw;
    if (e->polarity < 0) {
        delta = -delta; /* |delta| <= 32768, so negation cannot overflow */
    }
    e->position += (uint32_t)delta; /* modulo-2^32 accumulation (well defined for negatives) */
    return delta;
}
