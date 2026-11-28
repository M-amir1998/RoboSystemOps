/* Monotonic time helpers for the firmware core.
 *
 * Timestamps are uint32_t microseconds from a monotonic source and wrap every 2^32 us (~71.6 min).
 * Every comparison uses unsigned differences, which stay correct across one wrap provided the true
 * interval is below 2^31 us (~35.8 min). Never compare these values with host timestamps. */
#ifndef RSO_FW_RSO_TIME_H
#define RSO_FW_RSO_TIME_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef uint32_t rso_time_us_t;

#define RSO_TIME_HALF_RANGE_US 0x80000000u

/* Microseconds elapsed from `then` to `now`, correct across a single wrap. */
static inline uint32_t rso_elapsed_us(rso_time_us_t now, rso_time_us_t then)
{
    return (uint32_t)(now - then);
}

/* True once `now` is at or after `deadline` (deadline within +-2^31 us of now). */
static inline bool rso_deadline_reached(rso_time_us_t now, rso_time_us_t deadline)
{
    return (uint32_t)(now - deadline) < RSO_TIME_HALF_RANGE_US;
}

/* Signed difference a - b of two wrapping 32-bit counters, with fully defined conversion. */
static inline int32_t rso_wrap_diff_u32(uint32_t a, uint32_t b)
{
    const uint32_t d = (uint32_t)(a - b);
    return (d <= 0x7FFFFFFFu) ? (int32_t)d : -(int32_t)(~d) - 1;
}

/* Signed difference a - b of two wrapping 16-bit counters. */
static inline int32_t rso_wrap_diff_u16(uint16_t a, uint16_t b)
{
    const uint16_t d = (uint16_t)(a - b);
    return (d <= 0x7FFFu) ? (int32_t)d : (int32_t)d - 65536;
}

#ifdef __cplusplus
}
#endif

#endif /* RSO_FW_RSO_TIME_H */
