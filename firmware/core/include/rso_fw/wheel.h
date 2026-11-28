/* One wheel speed channel: encoder -> velocity estimate -> setpoint clamp + slew ->
 * feedforward + PI(D) -> motor duty with polarity, plus stall / encoder-freeze detection.
 *
 * sense() and control() are separate so the firmware keeps measuring while the drive is
 * disabled. control(enabled=false) forces duty 0 and resets the controller and setpoint ramp, so
 * re-enabling never resumes a stale command. */
#ifndef RSO_FW_WHEEL_H
#define RSO_FW_WHEEL_H

#include "rso_fw/encoder.h"
#include "rso_fw/pid.h"
#include "rso_fw/rso_time.h"
#include "rso_fw/slew.h"
#include "rso_fw/vel_estimator.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int8_t encoder_polarity; /* +1 / -1 */
    int8_t motor_polarity;   /* +1 / -1: sign of duty that drives the wheel forward */
    float rad_per_tick;
    float max_speed_rad_s;    /* setpoint clamp */
    float max_accel_rad_s2;   /* setpoint slew limit */
    float ff_gain;            /* duty per rad/s */
    float ff_accel_gain;      /* duty per rad/s^2 (inverts the first-order lag: ff_gain*tau) */
    float ff_deadband;        /* duty offset in the direction of the setpoint */
    float ff_min_speed_rad_s; /* no deadband offset below this |setpoint| (no chatter at 0) */
    rso_pid_config_t pid;
    uint8_t vel_window;
    float vel_lpf_alpha;
    uint32_t vel_max_gap_us;
    float stall_duty;           /* |duty| at or above which the wheel is expected to turn */
    float stall_speed_rad_s;    /* |measured speed| below which it is "not turning" */
    uint32_t stall_time_us;     /* the condition must persist this long */
    float tracking_error_rad_s; /* |setpoint - measured| above this ... */
    uint32_t tracking_time_us;  /* ... for this long latches a tracking fault (e.g. polarity) */
} rso_wheel_config_t;

typedef struct {
    rso_wheel_config_t cfg;
    rso_encoder_t enc;
    rso_vel_est_t vel;
    rso_slew_t slew;
    rso_pid_t pid;
    float target_rad_s;   /* clamped request */
    float setpoint_rad_s; /* after slew limit */
    float measured_rad_s;
    float duty; /* motor output, motor polarity applied */
    bool saturated;
    bool stalled; /* stall condition held for >= stall_time_us (latched) */
    bool stall_timing;
    rso_time_us_t stall_since_us;
    bool tracking_fault; /* tracking error held for >= tracking_time_us (latched) */
    bool tracking_timing;
    rso_time_us_t tracking_since_us;
    bool valid;
} rso_wheel_t;

/* Default configuration derived from the generated single-source robot parameters. */
void rso_wheel_default_config(rso_wheel_config_t *c, int8_t encoder_polarity,
                              int8_t motor_polarity);
bool rso_wheel_config_valid(const rso_wheel_config_t *c);
bool rso_wheel_init(rso_wheel_t *w, const rso_wheel_config_t *c);

/* Sample the encoder; call every control period, also while disabled. */
void rso_wheel_sense(rso_wheel_t *w, uint16_t encoder_raw, rso_time_us_t now);

/* Run the speed loop and return the motor duty in [-1, 1]. */
float rso_wheel_control(rso_wheel_t *w, float target_rad_s, bool enabled, float dt_s,
                        rso_time_us_t now);

/* Clear latched stall and tracking indications (only when the safety FSM clears faults). */
void rso_wheel_clear_faults(rso_wheel_t *w);

/* Prepare a controlled stop: when the wheel lags its setpoint in the same direction (e.g.
 * torque-limited), re-seed the ramp at the measured speed so deceleration starts immediately
 * instead of first ramping down through speeds the wheel never reached. */
void rso_wheel_begin_stop(rso_wheel_t *w);

#ifdef __cplusplus
}
#endif

#endif /* RSO_FW_WHEEL_H */
