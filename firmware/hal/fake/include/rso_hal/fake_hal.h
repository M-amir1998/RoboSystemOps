/* Deterministic fake HAL for host unit tests: a settable clock, scripted encoder counters,
 * recorded motor outputs and a bounded TX capture buffer. No threads, no OS calls. */
#ifndef RSO_HAL_FAKE_HAL_H
#define RSO_HAL_FAKE_HAL_H

#include "rso_hal/hal.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RSO_FAKE_TX_CAPACITY 1024u

typedef struct {
    uint32_t now_us;
    uint16_t encoder_raw[RSO_WHEEL_COUNT];
    float duty[RSO_WHEEL_COUNT];          /* applied output (0 while disabled) */
    float duty_register[RSO_WHEEL_COUNT]; /* latched value, retained across disable */
    uint32_t enable_rises_with_duty;      /* enables while the register held a non-zero duty */
    float last_enable_rise_duty[RSO_WHEEL_COUNT];
    bool motors_enabled;
    bool estop;
    bool battery_present;
    uint16_t battery_mv;
    uint32_t motor_set_calls;
    uint32_t enable_transitions;
    uint32_t hw_watchdog_kicks;
    uint8_t tx[RSO_FAKE_TX_CAPACITY];
    size_t tx_len;
    size_t tx_limit_per_call; /* 0 = unlimited; models a nearly-full UART FIFO */
    size_t tx_dropped;
} rso_fake_hal_t;

/* Initialise the fake and fill `hal` with function pointers bound to it. */
void rso_fake_hal_init(rso_fake_hal_t *f, rso_hal_t *hal);
void rso_fake_hal_advance_us(rso_fake_hal_t *f, uint32_t us);
/* Move captured TX bytes out (FIFO order); returns the number copied. */
size_t rso_fake_hal_take_tx(rso_fake_hal_t *f, uint8_t *out, size_t cap);

#ifdef __cplusplus
}
#endif

#endif /* RSO_HAL_FAKE_HAL_H */
