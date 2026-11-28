/* Wheel angular-velocity estimator: finite difference over a sliding window of timestamped
 * encoder positions, followed by a first-order low-pass filter.
 *
 * Uses actual sample timestamps, so a missed or late sample widens dt instead of corrupting the
 * estimate. A duplicate timestamp is ignored; a gap longer than `max_gap_us` resets the estimator
 * (the old samples no longer describe the current motion). Fixed-size storage, no allocation. */
#ifndef RSO_FW_VEL_ESTIMATOR_H
#define RSO_FW_VEL_ESTIMATOR_H

#include "rso_fw/rso_time.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RSO_VEL_WINDOW_MAX 8u
/* Samples closer than this to the newest stored sample are ignored (duplicate/back-to-back). */
#define RSO_VEL_MIN_SAMPLE_GAP_US 1000u

typedef struct {
    uint32_t pos[RSO_VEL_WINDOW_MAX + 1u];
    rso_time_us_t t_us[RSO_VEL_WINDOW_MAX + 1u];
    uint8_t head;   /* index of the newest sample */
    uint8_t count;  /* number of stored samples, <= window + 1 */
    uint8_t window; /* samples spanned by the difference, 1..RSO_VEL_WINDOW_MAX */
    float rad_per_tick;
    float lpf_alpha; /* (0, 1]; 1 disables filtering */
    uint32_t max_gap_us;
    float raw_rad_s;
    float filtered_rad_s;
    uint32_t resets; /* diagnostic: gap-triggered resets */
} rso_vel_est_t;

bool rso_vel_est_init(rso_vel_est_t *v, uint8_t window, float rad_per_tick, float lpf_alpha,
                      uint32_t max_gap_us);
void rso_vel_est_reset(rso_vel_est_t *v);
/* Add a sample; returns the filtered estimate in rad/s (0 until two samples exist). */
float rso_vel_est_update(rso_vel_est_t *v, uint32_t position, rso_time_us_t now);

#ifdef __cplusplus
}
#endif

#endif /* RSO_FW_VEL_ESTIMATOR_H */
