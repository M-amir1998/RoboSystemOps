#include "rso_hal/fake_hal.h"

#include <string.h>

static uint32_t fake_now(void *ctx)
{
    return ((const rso_fake_hal_t *)ctx)->now_us;
}

static uint16_t fake_encoder(void *ctx, uint8_t wheel)
{
    const rso_fake_hal_t *f = (const rso_fake_hal_t *)ctx;
    return (wheel < RSO_WHEEL_COUNT) ? f->encoder_raw[wheel] : 0u;
}

static void fake_motor_set(void *ctx, uint8_t wheel, float duty)
{
    rso_fake_hal_t *f = (rso_fake_hal_t *)ctx;
    f->motor_set_calls++;
    if (wheel >= RSO_WHEEL_COUNT) {
        return;
    }
    if (duty != duty) { /* NaN */
        duty = 0.0f;
    } else if (duty > 1.0f) {
        duty = 1.0f;
    } else if (duty < -1.0f) {
        duty = -1.0f;
    }
    /* Like a real PWM peripheral: the register latches even while the driver is disabled. */
    f->duty_register[wheel] = duty;
    f->duty[wheel] = f->motors_enabled ? duty : 0.0f;
}

static void fake_motor_enable(void *ctx, bool enable)
{
    rso_fake_hal_t *f = (rso_fake_hal_t *)ctx;
    if (f->motors_enabled != enable) {
        f->enable_transitions++;
        if (enable && (f->duty_register[RSO_WHEEL_LEFT] != 0.0f ||
                       f->duty_register[RSO_WHEEL_RIGHT] != 0.0f)) {
            f->enable_rises_with_duty++; /* bridge powered with a latched non-zero duty */
            f->last_enable_rise_duty[RSO_WHEEL_LEFT] = f->duty_register[RSO_WHEEL_LEFT];
            f->last_enable_rise_duty[RSO_WHEEL_RIGHT] = f->duty_register[RSO_WHEEL_RIGHT];
        }
    }
    f->motors_enabled = enable;
    /* The register is retained across a disable; only the applied output goes to zero. */
    f->duty[RSO_WHEEL_LEFT] = enable ? f->duty_register[RSO_WHEEL_LEFT] : 0.0f;
    f->duty[RSO_WHEEL_RIGHT] = enable ? f->duty_register[RSO_WHEEL_RIGHT] : 0.0f;
}

static size_t fake_tx_write(void *ctx, const uint8_t *data, size_t len)
{
    rso_fake_hal_t *f = (rso_fake_hal_t *)ctx;
    size_t n = len;
    if (f->tx_limit_per_call != 0u && n > f->tx_limit_per_call) {
        n = f->tx_limit_per_call;
    }
    const size_t room = RSO_FAKE_TX_CAPACITY - f->tx_len;
    if (n > room) {
        n = room;
    }
    if (n > 0u) {
        memcpy(&f->tx[f->tx_len], data, n);
        f->tx_len += n;
    }
    f->tx_dropped += len - n;
    return n;
}

static bool fake_estop(void *ctx)
{
    return ((const rso_fake_hal_t *)ctx)->estop;
}

static void fake_kick(void *ctx)
{
    ((rso_fake_hal_t *)ctx)->hw_watchdog_kicks++;
}

static bool fake_battery(void *ctx, uint16_t *mv)
{
    const rso_fake_hal_t *f = (const rso_fake_hal_t *)ctx;
    if (!f->battery_present || mv == NULL) {
        return false;
    }
    *mv = f->battery_mv;
    return true;
}

void rso_fake_hal_init(rso_fake_hal_t *f, rso_hal_t *hal)
{
    memset(f, 0, sizeof *f);
    hal->ctx = f;
    hal->now_us = fake_now;
    hal->encoder_raw = fake_encoder;
    hal->motor_set = fake_motor_set;
    hal->motor_enable = fake_motor_enable;
    hal->tx_write = fake_tx_write;
    hal->estop_asserted = fake_estop;
    hal->hw_watchdog_kick = fake_kick;
    hal->battery_mv = fake_battery;
}

void rso_fake_hal_advance_us(rso_fake_hal_t *f, uint32_t us)
{
    f->now_us += us; /* wraps like real hardware */
}

size_t rso_fake_hal_take_tx(rso_fake_hal_t *f, uint8_t *out, size_t cap)
{
    const size_t n = (f->tx_len < cap) ? f->tx_len : cap;
    memcpy(out, f->tx, n);
    memmove(f->tx, &f->tx[n], f->tx_len - n);
    f->tx_len -= n;
    return n;
}
