/* PID controller with feedforward input, derivative-on-measurement, output saturation and
 * conditional-integration anti-windup.
 *
 * The integrator is stored in output units (ki already applied), so retuning ki at runtime does not
 * bump the output. The integrator only advances when doing so would not push an already
 * saturated output further into saturation. Non-finite inputs or an invalid dt reset the
 * controller and produce a zero output: zero duty is the safe output of a wheel speed loop. */
#ifndef RSO_FW_PID_H
#define RSO_FW_PID_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float kp;          /* output per unit error */
    float ki;          /* output per (unit error * s) */
    float kd;          /* output per (unit error / s), applied to the measurement */
    float d_lpf_alpha; /* (0, 1] filter on the derivative term */
    float out_min;     /* e.g. -0.95 duty */
    float out_max;     /* e.g. +0.95 duty */
    float i_limit;     /* |integrator| bound, output units */
    float max_dt_s;    /* larger steps are treated as invalid (e.g. scheduler stall) */
} rso_pid_config_t;

typedef struct {
    rso_pid_config_t cfg;
    float integrator;
    float d_term;
    float prev_measured;
    float output;
    bool has_prev;
    bool saturated;
    bool valid;              /* config accepted */
    unsigned invalid_inputs; /* diagnostic counter */
} rso_pid_t;

bool rso_pid_config_valid(const rso_pid_config_t *c);
/* Returns false for an invalid config; the controller then always outputs 0. */
bool rso_pid_init(rso_pid_t *p, const rso_pid_config_t *c);
void rso_pid_reset(rso_pid_t *p);
float rso_pid_step(rso_pid_t *p, float setpoint, float measured, float feedforward, float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* RSO_FW_PID_H */
