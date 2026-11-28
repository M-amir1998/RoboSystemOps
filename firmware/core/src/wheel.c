#include "rso_fw/wheel.h"

#include "rso_fw/robot_params.h"

#include <math.h>
#include <stddef.h>

static float clampf(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

void rso_wheel_default_config(rso_wheel_config_t *c, int8_t encoder_polarity, int8_t motor_polarity)
{
    if (c == NULL) {
        return;
    }
    c->encoder_polarity = encoder_polarity;
    c->motor_polarity = motor_polarity;
    c->rad_per_tick = RSO_P_RAD_PER_TICK;
    c->max_speed_rad_s = RSO_P_MAX_WHEEL_RAD_S;
    c->max_accel_rad_s2 = RSO_P_MAX_WHEEL_ACCEL_RAD_S2;
    /* Inverse of the nominal steady-state map w = (|d| - db) / (1 - db) * w_noload. */
    c->ff_gain = (1.0f - RSO_P_DEADBAND_DUTY) / RSO_P_NO_LOAD_SPEED_RAD_S;
    /* For tau*dw/dt + w = K*u the input that tracks a ramp is u = (w + tau*dw/dt)/K, so the
     * integrator does not charge during setpoint ramps (which caused end-of-ramp overshoot). */
    c->ff_accel_gain = c->ff_gain * RSO_P_TIME_CONSTANT_S;
    c->ff_deadband = RSO_P_DEADBAND_DUTY;
    c->ff_min_speed_rad_s = 0.05f;
    /* PI by pole-zero cancellation of the nominal first-order wheel (tau), closed-loop time
     * constant ~60 ms: kp = tau / (K * t_cl), ki = kp / tau, K = w_noload / (1 - db). */
    const float plant_gain = RSO_P_NO_LOAD_SPEED_RAD_S / (1.0f - RSO_P_DEADBAND_DUTY);
    const float t_cl = 0.06f;
    c->pid.kp = RSO_P_TIME_CONSTANT_S / (plant_gain * t_cl);
    c->pid.ki = c->pid.kp / RSO_P_TIME_CONSTANT_S;
    c->pid.kd = 0.0f;
    c->pid.d_lpf_alpha = 1.0f;
    c->pid.out_min = -RSO_P_MAX_DUTY;
    c->pid.out_max = RSO_P_MAX_DUTY;
    c->pid.i_limit = 0.5f;
    c->pid.max_dt_s = 0.05f;
    c->vel_window = 4u;
    c->vel_lpf_alpha = 0.6f;
    c->vel_max_gap_us = 50000u;
    c->stall_duty = 0.35f;
    c->stall_speed_rad_s = 0.5f;
    c->stall_time_us = 300000u;
    c->tracking_error_rad_s = 3.0f;
    c->tracking_time_us = 500000u;
}

bool rso_wheel_config_valid(const rso_wheel_config_t *c)
{
    if (c == NULL) {
        return false;
    }
    const float vals[] = {
        c->rad_per_tick,  c->max_speed_rad_s,   c->max_accel_rad_s2,    c->ff_gain,
        c->ff_accel_gain, c->ff_deadband,       c->ff_min_speed_rad_s,  c->vel_lpf_alpha,
        c->stall_duty,    c->stall_speed_rad_s, c->tracking_error_rad_s};
    for (size_t i = 0; i < sizeof vals / sizeof vals[0]; ++i) {
        if (!isfinite(vals[i]) || vals[i] < 0.0f) {
            return false;
        }
    }
    return (c->encoder_polarity == 1 || c->encoder_polarity == -1) &&
           (c->motor_polarity == 1 || c->motor_polarity == -1) && c->rad_per_tick > 0.0f &&
           c->max_speed_rad_s > 0.0f && c->max_accel_rad_s2 > 0.0f && c->ff_deadband < 1.0f &&
           c->stall_duty > 0.0f && c->stall_duty <= 1.0f && c->stall_time_us > 0u &&
           c->tracking_error_rad_s > 0.0f && c->tracking_time_us > 0u && c->vel_window >= 1u &&
           c->vel_window <= RSO_VEL_WINDOW_MAX && c->vel_lpf_alpha > 0.0f &&
           c->vel_lpf_alpha <= 1.0f && c->vel_max_gap_us > 0u && rso_pid_config_valid(&c->pid) &&
           c->pid.out_max <= 1.0f && c->pid.out_min >= -1.0f;
}

bool rso_wheel_init(rso_wheel_t *w, const rso_wheel_config_t *c)
{
    if (w == NULL) {
        return false;
    }
    w->valid = rso_wheel_config_valid(c);
    w->target_rad_s = 0.0f;
    w->setpoint_rad_s = 0.0f;
    w->measured_rad_s = 0.0f;
    w->duty = 0.0f;
    w->saturated = false;
    w->stalled = false;
    w->stall_timing = false;
    w->stall_since_us = 0u;
    w->tracking_fault = false;
    w->tracking_timing = false;
    w->tracking_since_us = 0u;
    if (!w->valid) {
        return false;
    }
    w->cfg = *c;
    bool ok = rso_encoder_init(&w->enc, c->encoder_polarity);
    ok = rso_vel_est_init(&w->vel, c->vel_window, c->rad_per_tick, c->vel_lpf_alpha,
                          c->vel_max_gap_us) &&
         ok;
    ok = rso_slew_init(&w->slew, c->max_accel_rad_s2, 0.0f) && ok;
    ok = rso_pid_init(&w->pid, &c->pid) && ok;
    w->valid = ok;
    return ok;
}

void rso_wheel_sense(rso_wheel_t *w, uint16_t encoder_raw, rso_time_us_t now)
{
    if (w == NULL || !w->valid) {
        return;
    }
    (void)rso_encoder_update(&w->enc, encoder_raw);
    w->measured_rad_s = rso_vel_est_update(&w->vel, w->enc.position, now);
}

/* Persistence filter: `flag` latches once `condition` has held for `hold_us`. */
static void persist(bool condition, bool *timing, rso_time_us_t *since, bool *flag,
                    uint32_t hold_us, rso_time_us_t now)
{
    if (!condition) {
        *timing = false;
        return;
    }
    if (!*timing) {
        *timing = true;
        *since = now;
    } else if (rso_elapsed_us(now, *since) >= hold_us) {
        *flag = true; /* latched until rso_wheel_clear_faults() */
    }
}

static void update_stall(rso_wheel_t *w, bool enabled, rso_time_us_t now)
{
    const bool stall = enabled && fabsf(w->duty) >= w->cfg.stall_duty &&
                       fabsf(w->measured_rad_s) < w->cfg.stall_speed_rad_s;
    persist(stall, &w->stall_timing, &w->stall_since_us, &w->stalled, w->cfg.stall_time_us, now);
    const bool tracking =
        enabled && fabsf(w->setpoint_rad_s - w->measured_rad_s) > w->cfg.tracking_error_rad_s;
    persist(tracking, &w->tracking_timing, &w->tracking_since_us, &w->tracking_fault,
            w->cfg.tracking_time_us, now);
}

float rso_wheel_control(rso_wheel_t *w, float target_rad_s, bool enabled, float dt_s,
                        rso_time_us_t now)
{
    if (w == NULL || !w->valid) {
        return 0.0f;
    }
    if (!enabled) {
        w->target_rad_s = 0.0f;
        w->setpoint_rad_s = 0.0f;
        w->duty = 0.0f;
        w->saturated = false;
        rso_pid_reset(&w->pid);
        rso_slew_reset(&w->slew, 0.0f);
        update_stall(w, false, now);
        return 0.0f;
    }
    const float requested = isfinite(target_rad_s) ? target_rad_s : 0.0f;
    w->target_rad_s = clampf(requested, -w->cfg.max_speed_rad_s, w->cfg.max_speed_rad_s);
    const float previous_setpoint = w->setpoint_rad_s;
    w->setpoint_rad_s = rso_slew_step(&w->slew, w->target_rad_s, dt_s);
    const bool dt_ok = isfinite(dt_s) && dt_s > 0.0f;
    const float setpoint_rate = dt_ok ? (w->setpoint_rad_s - previous_setpoint) / dt_s : 0.0f;

    float ff = w->cfg.ff_gain * w->setpoint_rad_s + w->cfg.ff_accel_gain * setpoint_rate;
    if (w->setpoint_rad_s > w->cfg.ff_min_speed_rad_s) {
        ff += w->cfg.ff_deadband;
    } else if (w->setpoint_rad_s < -w->cfg.ff_min_speed_rad_s) {
        ff -= w->cfg.ff_deadband;
    }
    const float u = rso_pid_step(&w->pid, w->setpoint_rad_s, w->measured_rad_s, ff, dt_s);
    w->saturated = w->pid.saturated;
    w->duty = (w->cfg.motor_polarity > 0) ? u : -u;
    update_stall(w, true, now);
    return w->duty;
}

void rso_wheel_begin_stop(rso_wheel_t *w)
{
    if (w == NULL || !w->valid) {
        return;
    }
    const float sp = w->setpoint_rad_s;
    const float meas = w->measured_rad_s;
    if (sp * meas >= 0.0f && fabsf(meas) < fabsf(sp)) {
        rso_slew_reset(&w->slew, meas);
        w->setpoint_rad_s = meas; /* keeps the acceleration feedforward free of a step */
    }
}

void rso_wheel_clear_faults(rso_wheel_t *w)
{
    if (w != NULL) {
        w->stalled = false;
        w->stall_timing = false;
        w->tracking_fault = false;
        w->tracking_timing = false;
    }
}
