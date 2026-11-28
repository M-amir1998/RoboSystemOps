/* Hardware abstraction for the firmware core. The core only talks to hardware through this table;
 * implementations: fake HAL (host unit tests), SIL HAL (host plant), ESP32 HAL (target).
 *
 * Contract for implementations:
 *  - now_us(): monotonic, wrapping uint32 microseconds; must never go backwards except by wrap.
 *  - encoder_raw(): wrapping 16-bit quadrature count, sampled without blocking.
 *  - motor_set(): duty in [-1, 1]; implementations clamp again. The value is LATCHED in the
 *    driver register at any time (also while disabled) and applied only while enabled. The core
 *    therefore zeroes the duty before disabling and sets the new duty before enabling, so an
 *    enable never powers the bridge with a stale value.
 *  - motor_enable(false) must remove drive power at the driver (enable pin / coast or brake)
 *    independent of the duty value. This is a software path, NOT a certified safety function.
 *  - tx_write(): non-blocking; returns how many bytes were accepted (may be fewer than len).
 *  - Optional entries may be NULL. */
#ifndef RSO_HAL_HAL_H
#define RSO_HAL_HAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { RSO_WHEEL_LEFT = 0, RSO_WHEEL_RIGHT = 1, RSO_WHEEL_COUNT = 2 };

typedef struct rso_hal {
    void *ctx;
    uint32_t (*now_us)(void *ctx);
    uint16_t (*encoder_raw)(void *ctx, uint8_t wheel);
    void (*motor_set)(void *ctx, uint8_t wheel, float duty);
    void (*motor_enable)(void *ctx, bool enable);
    size_t (*tx_write)(void *ctx, const uint8_t *data, size_t len);
    /* optional */
    bool (*estop_asserted)(void *ctx);           /* physical stop input (true = asserted) */
    void (*hw_watchdog_kick)(void *ctx);         /* independent hardware watchdog */
    bool (*battery_mv)(void *ctx, uint16_t *mv); /* returns false when unavailable */
} rso_hal_t;

/* True when every mandatory entry is present. */
static inline bool rso_hal_valid(const rso_hal_t *h)
{
    return h != NULL && h->now_us != NULL && h->encoder_raw != NULL && h->motor_set != NULL &&
           h->motor_enable != NULL && h->tx_write != NULL;
}

#ifdef __cplusplus
}
#endif

#endif /* RSO_HAL_HAL_H */
