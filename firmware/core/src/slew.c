#include "rso_fw/slew.h"

#include <math.h>
#include <stddef.h>

bool rso_slew_init(rso_slew_t *s, float max_rate, float initial)
{
    if (s == NULL) {
        return false;
    }
    const bool ok = isfinite(max_rate) && max_rate > 0.0f && isfinite(initial);
    s->max_rate = ok ? max_rate : 0.0f; /* 0 rate: output frozen at its value */
    s->value = isfinite(initial) ? initial : 0.0f;
    return ok;
}

void rso_slew_reset(rso_slew_t *s, float value)
{
    if (s != NULL && isfinite(value)) {
        s->value = value;
    }
}

float rso_slew_step(rso_slew_t *s, float target, float dt_s)
{
    if (s == NULL) {
        return 0.0f;
    }
    if (!isfinite(target) || !isfinite(dt_s) || dt_s <= 0.0f) {
        return s->value;
    }
    const float max_step = s->max_rate * dt_s;
    const float diff = target - s->value;
    if (diff > max_step) {
        s->value += max_step;
    } else if (diff < -max_step) {
        s->value -= max_step;
    } else {
        s->value = target;
    }
    return s->value;
}
