#include "rso_fw/pid.h"

#include <math.h>
#include <stddef.h>

static float clampf(float x, float lo, float hi)
{
    if (x != x) { /* NaN would pass straight through the comparisons below */
        return 0.0f;
    }
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

bool rso_pid_config_valid(const rso_pid_config_t *c)
{
    if (c == NULL) {
        return false;
    }
    const float vals[] = {c->kp,      c->ki,      c->kd,      c->d_lpf_alpha,
                          c->out_min, c->out_max, c->i_limit, c->max_dt_s};
    for (size_t i = 0; i < sizeof vals / sizeof vals[0]; ++i) {
        if (!isfinite(vals[i])) {
            return false;
        }
    }
    return c->kp >= 0.0f && c->ki >= 0.0f && c->kd >= 0.0f && c->d_lpf_alpha > 0.0f &&
           c->d_lpf_alpha <= 1.0f && c->out_min < c->out_max && c->i_limit >= 0.0f &&
           c->max_dt_s > 0.0f;
}

bool rso_pid_init(rso_pid_t *p, const rso_pid_config_t *c)
{
    if (p == NULL) {
        return false;
    }
    p->valid = rso_pid_config_valid(c);
    if (p->valid) {
        p->cfg = *c;
    }
    p->invalid_inputs = 0u;
    rso_pid_reset(p);
    return p->valid;
}

void rso_pid_reset(rso_pid_t *p)
{
    if (p == NULL) {
        return;
    }
    p->integrator = 0.0f;
    p->d_term = 0.0f;
    p->prev_measured = 0.0f;
    p->output = 0.0f;
    p->has_prev = false;
    p->saturated = false;
}

float rso_pid_step(rso_pid_t *p, float setpoint, float measured, float feedforward, float dt_s)
{
    if (p == NULL || !p->valid) {
        return 0.0f;
    }
    if (!isfinite(setpoint) || !isfinite(measured) || !isfinite(feedforward) || !isfinite(dt_s) ||
        dt_s <= 0.0f || dt_s > p->cfg.max_dt_s) {
        p->invalid_inputs++;
        rso_pid_reset(p);
        return 0.0f;
    }
    const rso_pid_config_t *c = &p->cfg;
    const float error = setpoint - measured;

    if (c->kd > 0.0f && p->has_prev) {
        const float d_raw = -c->kd * (measured - p->prev_measured) / dt_s;
        p->d_term += c->d_lpf_alpha * (d_raw - p->d_term);
    }
    p->prev_measured = measured;
    p->has_prev = true;

    const float p_term = c->kp * error;
    const float i_candidate = clampf(p->integrator + c->ki * error * dt_s, -c->i_limit, c->i_limit);
    const float unsat_candidate = feedforward + p_term + i_candidate + p->d_term;
    const bool winds_up = (unsat_candidate > c->out_max && error > 0.0f) ||
                          (unsat_candidate < c->out_min && error < 0.0f);
    if (!winds_up) {
        p->integrator = i_candidate;
    }
    const float unsat = feedforward + p_term + p->integrator + p->d_term;
    if (!isfinite(unsat) || !isfinite(p->d_term) || !isfinite(p->integrator)) {
        /* Finite inputs can still overflow with extreme (but valid) gains: fail to zero. */
        p->invalid_inputs++;
        rso_pid_reset(p);
        return 0.0f;
    }
    p->output = clampf(unsat, c->out_min, c->out_max);
    p->saturated = (unsat > c->out_max) || (unsat < c->out_min);
    return p->output;
}
