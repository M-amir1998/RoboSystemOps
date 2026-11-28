#include "rso_fw/vel_estimator.h"

#include <math.h>
#include <stddef.h>

bool rso_vel_est_init(rso_vel_est_t *v, uint8_t window, float rad_per_tick, float lpf_alpha,
                      uint32_t max_gap_us)
{
    if (v == NULL) {
        return false;
    }
    const bool ok = window >= 1u && window <= RSO_VEL_WINDOW_MAX && isfinite(rad_per_tick) &&
                    rad_per_tick > 0.0f && isfinite(lpf_alpha) && lpf_alpha > 0.0f &&
                    lpf_alpha <= 1.0f && max_gap_us > 0u;
    v->window = ok ? window : 1u;
    v->rad_per_tick = ok ? rad_per_tick : 0.0f;
    v->lpf_alpha = ok ? lpf_alpha : 1.0f;
    v->max_gap_us = ok ? max_gap_us : 1u;
    v->resets = 0u;
    rso_vel_est_reset(v);
    return ok;
}

void rso_vel_est_reset(rso_vel_est_t *v)
{
    if (v == NULL) {
        return;
    }
    v->head = 0u;
    v->count = 0u;
    v->raw_rad_s = 0.0f;
    v->filtered_rad_s = 0.0f;
}

float rso_vel_est_update(rso_vel_est_t *v, uint32_t position, rso_time_us_t now)
{
    if (v == NULL || v->rad_per_tick <= 0.0f) {
        return 0.0f;
    }
    const uint8_t slots = (uint8_t)(v->window + 1u);
    if (v->count > 0u) {
        const uint32_t gap = rso_elapsed_us(now, v->t_us[v->head]);
        if (gap < RSO_VEL_MIN_SAMPLE_GAP_US) {
            /* Back-to-back or duplicate samples: a window of near-coincident timestamps would
             * divide quantization noise by a tiny dt. Keep the previous estimate; the encoder
             * position keeps accumulating and the next spaced sample uses it. */
            return v->filtered_rad_s;
        }
        if (gap > v->max_gap_us) {
            rso_vel_est_reset(v);
            v->resets++;
        }
    }
    v->head = (uint8_t)((v->count == 0u) ? 0u : (v->head + 1u) % slots);
    v->pos[v->head] = position;
    v->t_us[v->head] = now;
    if (v->count < slots) {
        v->count++;
    }
    if (v->count < 2u) {
        return v->filtered_rad_s;
    }
    const uint8_t span = (uint8_t)(v->count - 1u); /* <= window */
    const uint8_t oldest = (uint8_t)((v->head + slots - span) % slots);
    const uint32_t dt_us = rso_elapsed_us(now, v->t_us[oldest]);
    const int32_t dticks = rso_wrap_diff_u32(position, v->pos[oldest]);
    v->raw_rad_s = ((float)dticks * v->rad_per_tick) / ((float)dt_us * 1.0e-6f);
    v->filtered_rad_s += v->lpf_alpha * (v->raw_rad_s - v->filtered_rad_s);
    return v->filtered_rad_s;
}
