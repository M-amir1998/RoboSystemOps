#include "rso_fw/firmware.h"

#include <math.h>
#include <string.h>

#include "rso_fw/robot_params.h"

#define US_PER_MS 1000u

const char *rso_fw_state_name(rso_fw_state_t s)
{
    switch (s) {
    case RSO_FW_BOOT:
        return "BOOT";
    case RSO_FW_DISARMED:
        return "DISARMED";
    case RSO_FW_ACTIVE:
        return "ACTIVE";
    case RSO_FW_STOPPING:
        return "STOPPING";
    case RSO_FW_FAULT_LATCHED:
        return "FAULT_LATCHED";
    case RSO_FW_ESTOP:
        return "ESTOP";
    default:
        return "UNKNOWN";
    }
}

void rso_fw_default_config(rso_fw_config_t *c)
{
    if (c == NULL) {
        return;
    }
    memset(c, 0, sizeof *c);
    c->boot_id = 0x52534F31u;
    c->command_timeout_ms = (uint16_t)RSO_FW_MAX_CMD_TIMEOUT_MS;
    c->heartbeat_timeout_ms = 500u;
    c->max_wheel_mrad_s = (int32_t)(RSO_P_MAX_WHEEL_RAD_S * 1000.0f + 0.5f);
    c->telemetry_period_ms = (uint16_t)RSO_P_TELEMETRY_PERIOD_MS;
    c->diag_period_ms = 1000u;
    c->stop_timeout_us = 1500000u;
    c->stop_speed_rad_s = 0.2f;
    c->overrun_limit_us = 50000u;
    c->battery_min_mv = 0u;
    rso_wheel_default_config(&c->wheel[RSO_WHEEL_LEFT], 1, 1);
    rso_wheel_default_config(&c->wheel[RSO_WHEEL_RIGHT], 1, 1);
}

bool rso_fw_config_valid(const rso_fw_config_t *c)
{
    if (c == NULL) {
        return false;
    }
    const int32_t compiled_max = (int32_t)(RSO_P_MAX_WHEEL_RAD_S * 1000.0f + 0.5f);
    if (!(c->command_timeout_ms >= RSO_FW_MIN_CMD_TIMEOUT_MS &&
          c->command_timeout_ms <= RSO_FW_MAX_CMD_TIMEOUT_MS && c->heartbeat_timeout_ms > 0u &&
          c->max_wheel_mrad_s > 0 && c->max_wheel_mrad_s <= compiled_max &&
          c->telemetry_period_ms > 0u && c->diag_period_ms > 0u && c->stop_timeout_us > 0u &&
          c->stop_timeout_us <= RSO_FW_MAX_STOP_TIMEOUT_US && isfinite(c->stop_speed_rad_s) &&
          c->stop_speed_rad_s > 0.0f && c->overrun_limit_us > 0u &&
          rso_wheel_config_valid(&c->wheel[RSO_WHEEL_LEFT]) &&
          rso_wheel_config_valid(&c->wheel[RSO_WHEEL_RIGHT]))) {
        return false;
    }
    /* Any control gap the wheel loops cannot absorb (PID max_dt, estimator max gap) must latch
     * TIMING_OVERRUN first, instead of silently zeroing duty or blanking the speed estimate. */
    for (unsigned w = 0; w < RSO_WHEEL_COUNT; ++w) {
        const float pid_max_us = c->wheel[w].pid.max_dt_s * 1.0e6f;
        if ((float)c->overrun_limit_us > pid_max_us ||
            c->overrun_limit_us > c->wheel[w].vel_max_gap_us) {
            return false;
        }
    }
    return true;
}

/* ---- helpers ------------------------------------------------------------------------------ */

static rso_time_us_t now_us(const rso_fw_t *fw)
{
    return fw->hal.now_us(fw->hal.ctx);
}

static void send(rso_fw_t *fw, rso_packet_t *p)
{
    p->seq = fw->tx_seq++;
    uint8_t frame[RSO_MAX_FRAME];
    const size_t n = rso_frame_encode(p, frame, sizeof frame);
    if (n > 0u) {
        (void)rso_txq_push(&fw->tx, frame, n); /* a full queue drops the whole frame (counted) */
    }
}

static void send_ack(rso_fw_t *fw, uint8_t type, uint16_t seq, rso_ack_result_t result)
{
    rso_msg_ack_t a = {type, seq, (uint8_t)result};
    rso_packet_t p;
    rso_msg_ack_encode(&a, &p);
    send(fw, &p);
}

static void latch(rso_fw_t *fw, unsigned bit)
{
    const uint32_t mask = RSO_FAULT_BIT(bit);
    if ((fw->fault_flags & mask) != 0u) {
        return;
    }
    fw->fault_flags |= mask;
    rso_msg_fault_event_t e = {fw->time_ms, (uint8_t)fw->state, fw->fault_flags, (uint8_t)bit};
    rso_packet_t p;
    rso_msg_fault_event_encode(&e, &p);
    send(fw, &p);
}

static void cut_drive(rso_fw_t *fw)
{
    /* Zero the latched duty BEFORE disabling: the driver retains its register across a disable
     * (hal.h), so the next enable must never power the bridge with a pre-cut value. */
    fw->hal.motor_set(fw->hal.ctx, RSO_WHEEL_LEFT, 0.0f);
    fw->hal.motor_set(fw->hal.ctx, RSO_WHEEL_RIGHT, 0.0f);
    fw->hal.motor_enable(fw->hal.ctx, false);
}

/* Severity order used when several events coincide: ESTOP > FAULT_LATCHED > DISARMED. */
static int severity(rso_fw_state_t s)
{
    return (s == RSO_FW_ESTOP) ? 3 : (s == RSO_FW_FAULT_LATCHED) ? 2 : 1;
}

/* Immediate: drive power removed now, no ramp (used when the speed loop cannot be trusted). */
static void enter_immediate(rso_fw_t *fw, rso_fw_state_t target, rso_stop_reason_t reason)
{
    if (fw->state == RSO_FW_ESTOP && target != RSO_FW_ESTOP) {
        return; /* never downgrade from ESTOP */
    }
    if (fw->state == RSO_FW_FAULT_LATCHED && target == RSO_FW_DISARMED) {
        return;
    }
    fw->state = target;
    fw->last_stop_reason = reason;
    fw->cmd_valid = false;
    cut_drive(fw);
}

/* Controlled: ramp the setpoints to zero with the drive enabled, then enter `target`. */
static void request_stop(rso_fw_t *fw, rso_fw_state_t target, rso_stop_reason_t reason)
{
    fw->cmd_valid = false;
    if (fw->state == RSO_FW_ACTIVE) {
        fw->state = RSO_FW_STOPPING;
        fw->stop_target = target;
        fw->stopping_since_us = now_us(fw);
        fw->stop_settled = false;
        fw->last_stop_reason = reason;
        /* Ramp down from where the wheels actually are, not from an unreached setpoint. */
        rso_wheel_begin_stop(&fw->wheel[RSO_WHEEL_LEFT]);
        rso_wheel_begin_stop(&fw->wheel[RSO_WHEEL_RIGHT]);
    } else if (fw->state == RSO_FW_STOPPING) {
        if (severity(target) > severity(fw->stop_target)) {
            fw->stop_target = target;
            fw->last_stop_reason = reason;
        }
    } else if (fw->state == RSO_FW_DISARMED && target != RSO_FW_DISARMED) {
        fw->state = target;
        fw->last_stop_reason = reason;
    }
}

static uint32_t make_session_id(rso_fw_t *fw, uint32_t nonce)
{
    fw->session_counter++;
    uint32_t x = fw->cfg.boot_id ^ (fw->session_counter * 0x9E3779B9u) ^ nonce;
    x ^= x >> 16;
    x *= 0x7FEB352Du;
    x ^= x >> 15;
    x *= 0x846CA68Bu;
    x ^= x >> 16;
    if (x == 0u || x == fw->session_id) {
        x = fw->session_id + 1u;
        if (x == 0u) {
            x = 1u;
        }
    }
    return x;
}

static bool host_fresh(const rso_fw_t *fw, rso_time_us_t now)
{
    /* host_seen is cleared by rso_fw_step once the window passes (sticky expiry), so a silence
     * of 2^32 us + epsilon cannot alias back to "fresh" through the wrapping difference. */
    return fw->host_seen && rso_elapsed_us(now, fw->last_host_rx_us) <=
                                (uint32_t)fw->cfg.heartbeat_timeout_ms * US_PER_MS;
}

static bool battery_low_or_unknown(const rso_fw_t *fw)
{
    if (fw->cfg.battery_min_mv == 0u) {
        return false;
    }
    uint16_t mv = 0u;
    /* Fail closed: with monitoring configured, an unreadable battery counts as a fault cause. */
    if (fw->hal.battery_mv == NULL || !fw->hal.battery_mv(fw->hal.ctx, &mv)) {
        return true;
    }
    return mv < fw->cfg.battery_min_mv;
}

static bool fault_cause_present(const rso_fw_t *fw)
{
    if ((fw->fault_flags & RSO_FAULT_BIT(RSO_FAULT_CONFIG_INVALID)) != 0u) {
        return true;
    }
    if (fw->hal.estop_asserted != NULL && fw->hal.estop_asserted(fw->hal.ctx)) {
        return true;
    }
    return battery_low_or_unknown(fw);
}

/* ---- RX dispatch ---------------------------------------------------------------------------- */

static void reject(rso_fw_t *fw)
{
    fw->counters.rx_rejected++;
}

static void on_hello(rso_fw_t *fw, const rso_packet_t *p, rso_time_us_t now)
{
    rso_msg_hello_t m;
    if (!rso_msg_hello_decode(p, &m)) {
        reject(fw);
        return;
    }
    if (m.version != RSO_PROTO_VERSION) {
        send_ack(fw, p->type, p->seq, RSO_ACK_UNSUPPORTED);
        return;
    }
    /* New session: forget the old session's sequence state and any pending command. */
    fw->session_id = make_session_id(fw, m.host_nonce);
    fw->have_cmd_seq = false;
    fw->cmd_valid = false;
    fw->host_seen = true;
    fw->last_host_rx_us = now;
    fw->host_seen = true; /* any valid current-session traffic refreshes liveness */
    if (fw->state == RSO_FW_ACTIVE || fw->state == RSO_FW_STOPPING) {
        request_stop(fw, RSO_FW_DISARMED, RSO_STOP_RECONNECT);
    }
    rso_msg_hello_ack_t a = {fw->session_id,
                             m.host_nonce,
                             (uint8_t)RSO_PROTO_VERSION,
                             (uint8_t)RSO_FW_VERSION_MAJOR,
                             (uint8_t)RSO_FW_VERSION_MINOR,
                             (uint8_t)RSO_FW_VERSION_PATCH,
                             fw->cfg.command_timeout_ms,
                             fw->cfg.max_wheel_mrad_s,
                             (uint16_t)RSO_P_CONTROL_PERIOD_US};
    rso_packet_t out;
    rso_msg_hello_ack_encode(&a, &out);
    send(fw, &out);
}

static bool session_ok(const rso_fw_t *fw, uint32_t session_id)
{
    return fw->session_id != 0u && session_id == fw->session_id;
}

static void on_arm(rso_fw_t *fw, const rso_packet_t *p, rso_time_us_t now)
{
    rso_msg_session_t m;
    if (!rso_msg_session_decode(p, &m)) {
        reject(fw);
        return;
    }
    rso_ack_result_t r = RSO_ACK_OK;
    if (!session_ok(fw, m.session_id)) {
        r = RSO_ACK_BAD_SESSION;
    } else if (fw->state == RSO_FW_FAULT_LATCHED || fw->state == RSO_FW_ESTOP) {
        r = RSO_ACK_FAULT_ACTIVE;
    } else if (fw->state != RSO_FW_DISARMED) {
        r = RSO_ACK_BAD_STATE;
    } else if (!host_fresh(fw, now)) {
        r = RSO_ACK_NO_HEARTBEAT;
    }
    if (r == RSO_ACK_OK) {
        fw->last_host_rx_us = now;
        fw->host_seen = true; /* any valid current-session traffic refreshes liveness */
        fw->state = RSO_FW_ACTIVE;
        fw->last_stop_reason = RSO_STOP_NONE;
        fw->cmd_valid = false;
        /* The sequence baseline is kept: only HELLO (a new session) resets it, so a delayed or
         * duplicated command from before this ARM is still rejected as stale. */
        fw->last_valid_cmd_us = now; /* the watchdog starts now: the host must stream commands */
    } else {
        reject(fw);
    }
    send_ack(fw, p->type, p->seq, r);
}

static void on_disarm(rso_fw_t *fw, const rso_packet_t *p)
{
    rso_msg_session_t m;
    if (!rso_msg_session_decode(p, &m)) {
        reject(fw);
        return;
    }
    /* Stop requests are honoured from any session. */
    request_stop(fw, RSO_FW_DISARMED, RSO_STOP_DISARM_REQUEST);
    send_ack(fw, p->type, p->seq, RSO_ACK_OK);
}

static void on_clear_faults(rso_fw_t *fw, const rso_packet_t *p)
{
    rso_msg_session_t m;
    if (!rso_msg_session_decode(p, &m)) {
        reject(fw);
        return;
    }
    rso_ack_result_t r = RSO_ACK_OK;
    if (!session_ok(fw, m.session_id)) {
        r = RSO_ACK_BAD_SESSION;
    } else if (fw->state == RSO_FW_ACTIVE || fw->state == RSO_FW_STOPPING) {
        r = RSO_ACK_BAD_STATE;
    } else if (fw->state == RSO_FW_FAULT_LATCHED || fw->state == RSO_FW_ESTOP) {
        if (fault_cause_present(fw)) {
            r = RSO_ACK_FAULT_ACTIVE;
        } else {
            fw->fault_flags = 0u;
            rso_wheel_clear_faults(&fw->wheel[RSO_WHEEL_LEFT]);
            rso_wheel_clear_faults(&fw->wheel[RSO_WHEEL_RIGHT]);
            fw->state = RSO_FW_DISARMED; /* never directly back to ACTIVE */
        }
    }
    if (r != RSO_ACK_OK) {
        reject(fw);
    }
    send_ack(fw, p->type, p->seq, r);
}

static void on_estop(rso_fw_t *fw, const rso_packet_t *p)
{
    rso_msg_estop_t m;
    if (!rso_msg_estop_decode(p, &m)) {
        reject(fw);
        return;
    }
    latch(fw, RSO_FAULT_ESTOP_MSG);
    enter_immediate(fw, RSO_FW_ESTOP, RSO_STOP_ESTOP);
    send_ack(fw, p->type, p->seq, RSO_ACK_OK);
}

static bool wheel_value_ok(int32_t mrad_s, int32_t limit)
{
    return mrad_s >= -limit && mrad_s <= limit;
}

static void on_wheel_cmd(rso_fw_t *fw, const rso_packet_t *p, rso_time_us_t now)
{
    rso_msg_wheel_cmd_t m;
    if (!rso_msg_wheel_cmd_decode(p, &m) || !session_ok(fw, m.session_id) ||
        fw->state != RSO_FW_ACTIVE ||
        (fw->have_cmd_seq && !rso_seq_newer(p->seq, fw->last_cmd_seq)) ||
        !wheel_value_ok(m.left_mrad_s, fw->cfg.max_wheel_mrad_s) ||
        !wheel_value_ok(m.right_mrad_s, fw->cfg.max_wheel_mrad_s) || m.ttl_ms == 0u) {
        reject(fw); /* no actuator change on any invalid command */
        return;
    }
    uint32_t ttl_ms = m.ttl_ms; /* the firmware caps the host's TTL at its own timeout */
    if (ttl_ms > fw->cfg.command_timeout_ms) {
        ttl_ms = fw->cfg.command_timeout_ms;
    }
    fw->cmd_rad_s[RSO_WHEEL_LEFT] = (float)m.left_mrad_s * 0.001f;
    fw->cmd_rad_s[RSO_WHEEL_RIGHT] = (float)m.right_mrad_s * 0.001f;
    fw->cmd_received_us = now;
    fw->cmd_age_saturated = false;
    fw->cmd_expires_us = now + ttl_ms * US_PER_MS;
    fw->cmd_valid = true;
    fw->last_valid_cmd_us = now;
    fw->last_host_rx_us = now;
    fw->host_seen = true; /* any valid current-session traffic refreshes liveness */
    fw->last_cmd_seq = p->seq;
    fw->have_cmd_seq = true;
}

static void on_heartbeat(rso_fw_t *fw, const rso_packet_t *p, rso_time_us_t now)
{
    rso_msg_heartbeat_t m;
    if (!rso_msg_heartbeat_decode(p, &m) || !session_ok(fw, m.session_id)) {
        reject(fw);
        return;
    }
    fw->last_host_rx_us = now;
    fw->host_seen = true; /* any valid current-session traffic refreshes liveness */
}

static void on_config_set(rso_fw_t *fw, const rso_packet_t *p)
{
    rso_msg_config_set_t m;
    if (!rso_msg_config_set_decode(p, &m)) {
        reject(fw);
        return;
    }
    rso_ack_result_t r = RSO_ACK_OK;
    if (!session_ok(fw, m.session_id)) {
        r = RSO_ACK_BAD_SESSION;
    } else if (fw->state != RSO_FW_DISARMED) {
        r = RSO_ACK_BAD_STATE;
    } else if (m.command_timeout_ms < RSO_FW_MIN_CMD_TIMEOUT_MS ||
               m.command_timeout_ms > fw->compiled.command_timeout_ms || m.max_wheel_mrad_s <= 0 ||
               m.max_wheel_mrad_s > fw->compiled.max_wheel_mrad_s) {
        r = RSO_ACK_OUT_OF_RANGE; /* limits can only be lowered */
    } else {
        fw->cfg.command_timeout_ms = m.command_timeout_ms;
        fw->cfg.max_wheel_mrad_s = m.max_wheel_mrad_s;
    }
    if (r != RSO_ACK_OK) {
        reject(fw);
    }
    send_ack(fw, p->type, p->seq, r);
}

static void dispatch(rso_fw_t *fw, const rso_packet_t *p)
{
    const rso_time_us_t now = now_us(fw);
    fw->counters.rx_packets++;
    switch (p->type) {
    case RSO_MSG_HELLO:
        on_hello(fw, p, now);
        break;
    case RSO_MSG_ARM:
        on_arm(fw, p, now);
        break;
    case RSO_MSG_DISARM:
        on_disarm(fw, p);
        break;
    case RSO_MSG_CLEAR_FAULTS:
        on_clear_faults(fw, p);
        break;
    case RSO_MSG_ESTOP:
        on_estop(fw, p);
        break;
    case RSO_MSG_WHEEL_CMD:
        on_wheel_cmd(fw, p, now);
        break;
    case RSO_MSG_HEARTBEAT:
        on_heartbeat(fw, p, now);
        break;
    case RSO_MSG_CONFIG_SET:
        on_config_set(fw, p);
        break;
    default:
        fw->counters.rx_unknown_type++;
        reject(fw);
        break;
    }
}

static void drain_tx(rso_fw_t *fw);

void rso_fw_rx(rso_fw_t *fw, const uint8_t *data, size_t len)
{
    if (fw == NULL || !fw->valid || data == NULL) {
        return;
    }
    for (size_t i = 0; i < len; ++i) {
        rso_packet_t p;
        if (rso_decoder_feed(&fw->rx, data[i], &p) == RSO_DEC_PACKET) {
            dispatch(fw, &p);
        }
    }
    drain_tx(fw); /* replies (ACK, HELLO_ACK, FAULT_EVENT) leave without waiting a period */
}

/* ---- control step --------------------------------------------------------------------------- */

static int32_t to_milli(float v)
{
    const float x = v * 1000.0f;
    if (!(x > -2.0e9f && x < 2.0e9f)) {
        return 0;
    }
    return (int32_t)lroundf(x);
}

static void send_telemetry(rso_fw_t *fw, rso_time_us_t now)
{
    const rso_wheel_t *l = &fw->wheel[RSO_WHEEL_LEFT];
    const rso_wheel_t *r = &fw->wheel[RSO_WHEEL_RIGHT];
    uint16_t age = 0xFFFFu; /* no command accepted in this session */
    if (fw->have_cmd_seq) {
        const uint32_t a = rso_elapsed_us(now, fw->cmd_received_us) / US_PER_MS;
        age = (fw->cmd_age_saturated || a > 0xFFFEu) ? 0xFFFEu : (uint16_t)a;
    }
    rso_msg_telemetry_t t;
    t.fw_time_ms = fw->time_ms;
    t.state = (uint8_t)fw->state;
    t.last_stop_reason = (uint8_t)fw->last_stop_reason;
    t.fault_flags = fw->fault_flags;
    t.left_pos_ticks = rso_u32_to_i32(l->enc.position);
    t.right_pos_ticks = rso_u32_to_i32(r->enc.position);
    t.left_vel_mrad_s = to_milli(l->measured_rad_s);
    t.right_vel_mrad_s = to_milli(r->measured_rad_s);
    t.left_duty_permille = (int16_t)to_milli(l->duty);
    t.right_duty_permille = (int16_t)to_milli(r->duty);
    t.last_cmd_seq = fw->last_cmd_seq;
    t.cmd_age_ms = age;
    rso_packet_t p;
    rso_msg_telemetry_encode(&t, &p);
    send(fw, &p);
}

static uint16_t sat16(uint32_t v)
{
    return (v > 0xFFFFu) ? 0xFFFFu : (uint16_t)v;
}

static void send_diag(rso_fw_t *fw)
{
    const rso_decoder_stats_t *s = &fw->rx.stats;
    rso_msg_diag_t d;
    d.rx_packets = s->packets;
    d.rx_crc_errors = s->crc_errors;
    d.rx_framing_errors =
        s->cobs_errors + s->oversize + s->short_frames + s->length_errors + s->version_errors;
    d.rx_rejected = fw->counters.rx_rejected;
    d.watchdog_trips = fw->counters.watchdog_trips;
    d.loop_overruns = fw->counters.loop_overruns;
    d.max_loop_us = fw->counters.max_loop_us;
    d.tx_dropped = sat16(fw->tx.dropped_frames);
    rso_packet_t p;
    rso_msg_diag_encode(&d, &p);
    send(fw, &p);
}

static void drain_tx(rso_fw_t *fw)
{
    for (int guard = 0; guard < 4; ++guard) { /* bounded: at most two contiguous spans */
        const uint8_t *data = NULL;
        const size_t avail = rso_txq_peek(&fw->tx, &data);
        if (avail == 0u) {
            return;
        }
        const size_t n = fw->hal.tx_write(fw->hal.ctx, data, avail);
        rso_txq_consume(&fw->tx, n);
        if (n < avail) {
            return; /* UART FIFO full: the rest goes next period, byte order preserved */
        }
    }
}

static void check_wheel_faults(rso_fw_t *fw)
{
    static const unsigned stall_bit[RSO_WHEEL_COUNT] = {RSO_FAULT_STALL_LEFT,
                                                        RSO_FAULT_STALL_RIGHT};
    static const unsigned track_bit[RSO_WHEEL_COUNT] = {RSO_FAULT_TRACKING_LEFT,
                                                        RSO_FAULT_TRACKING_RIGHT};
    bool fault = false;
    for (unsigned w = 0; w < RSO_WHEEL_COUNT; ++w) {
        if (fw->wheel[w].stalled) {
            latch(fw, stall_bit[w]);
            fault = true;
        }
        if (fw->wheel[w].tracking_fault) {
            latch(fw, track_bit[w]);
            fault = true;
        }
    }
    if (fault && (fw->state == RSO_FW_ACTIVE || fw->state == RSO_FW_STOPPING)) {
        enter_immediate(fw, RSO_FW_FAULT_LATCHED, RSO_STOP_FAULT);
    }
}

void rso_fw_step(rso_fw_t *fw)
{
    if (fw == NULL || !fw->valid) {
        return;
    }
    const rso_time_us_t now = now_us(fw);
    const uint32_t nominal_us = RSO_P_CONTROL_PERIOD_US;
    const uint32_t dt_us = fw->stepped ? rso_elapsed_us(now, fw->last_step_us) : nominal_us;
    if (fw->stepped && dt_us == 0u) {
        /* No time has passed: skip the control update, but never skip the physical stop input,
         * and treat a clock that stays frozen as a fault (watchdogs cannot run on it). */
        if (fw->hal.estop_asserted != NULL && fw->hal.estop_asserted(fw->hal.ctx)) {
            latch(fw, RSO_FAULT_ESTOP_INPUT);
            enter_immediate(fw, RSO_FW_ESTOP, RSO_STOP_ESTOP);
        }
        if (fw->stuck_clock_steps < 0xFFu) {
            fw->stuck_clock_steps++;
        }
        if (fw->stuck_clock_steps >= RSO_FW_STUCK_CLOCK_STEPS) {
            latch(fw, RSO_FAULT_CLOCK_STUCK);
            enter_immediate(fw, RSO_FW_FAULT_LATCHED, RSO_STOP_FAULT);
        }
        drain_tx(fw);
        return;
    }
    fw->stuck_clock_steps = 0u;
    /* Free-running millisecond clock for the wire (wraps at 2^32 ms, not at 2^32 us / 1000). */
    if (fw->stepped) {
        const uint32_t total_us = fw->time_rem_us + dt_us;
        fw->time_ms += total_us / US_PER_MS;
        fw->time_rem_us = total_us % US_PER_MS;
    }
    if (!fw->stepped) {
        /* Schedules start at the first step, not at time 0: a deadline of 0 is "in the past"
         * only while now < 2^31 us, so a warm start late in the clock range would otherwise
         * suppress telemetry for up to ~35 minutes. */
        fw->next_telemetry_us = now;
        fw->next_diag_us = now;
    }
    fw->stepped = true;
    fw->last_step_us = now;
    const float dt_s = (float)dt_us * 1.0e-6f;

    if (dt_us > 2u * nominal_us && fw->counters.loop_overruns < 0xFFFFu) {
        fw->counters.loop_overruns++;
    }
    if ((fw->state == RSO_FW_ACTIVE || fw->state == RSO_FW_STOPPING) &&
        dt_us > fw->cfg.overrun_limit_us) {
        latch(fw, RSO_FAULT_TIMING_OVERRUN);
        enter_immediate(fw, RSO_FW_FAULT_LATCHED, RSO_STOP_FAULT);
    }
    if (fw->state == RSO_FW_BOOT) {
        fw->state = RSO_FW_DISARMED; /* self-check passed in init: HAL and config valid */
    }

    for (uint8_t w = 0; w < (uint8_t)RSO_WHEEL_COUNT; ++w) {
        rso_wheel_sense(&fw->wheel[w], fw->hal.encoder_raw(fw->hal.ctx, w), now);
    }

    /* Independent inputs. */
    if (fw->hal.estop_asserted != NULL && fw->hal.estop_asserted(fw->hal.ctx)) {
        latch(fw, RSO_FAULT_ESTOP_INPUT);
        enter_immediate(fw, RSO_FW_ESTOP, RSO_STOP_ESTOP);
    }
    if (battery_low_or_unknown(fw)) {
        uint16_t mv = 0u;
        const bool readable = fw->hal.battery_mv != NULL && fw->hal.battery_mv(fw->hal.ctx, &mv);
        latch(fw, readable ? RSO_FAULT_BATTERY_LOW : RSO_FAULT_BATTERY_UNAVAILABLE);
        request_stop(fw, RSO_FW_FAULT_LATCHED, RSO_STOP_BATTERY);
    }

    /* Sticky expiries: evaluated every period so wrapping differences cannot alias later. */
    if (fw->host_seen && rso_elapsed_us(now, fw->last_host_rx_us) >
                             (uint32_t)fw->cfg.heartbeat_timeout_ms * US_PER_MS) {
        fw->host_seen = false;
    }
    if (fw->have_cmd_seq && !fw->cmd_age_saturated &&
        rso_elapsed_us(now, fw->cmd_received_us) >= 0xFFFEu * US_PER_MS) {
        fw->cmd_age_saturated = true;
    }

    /* Command watchdog (monotonic firmware time only) and per-command TTL. */
    if (fw->state == RSO_FW_ACTIVE) {
        if (rso_elapsed_us(now, fw->last_valid_cmd_us) >
            (uint32_t)fw->cfg.command_timeout_ms * US_PER_MS) {
            if (fw->counters.watchdog_trips < 0xFFFFu) {
                fw->counters.watchdog_trips++;
            }
            latch(fw, RSO_FAULT_CMD_TIMEOUT);
            request_stop(fw, RSO_FW_FAULT_LATCHED, RSO_STOP_CMD_TIMEOUT);
        } else if (fw->cmd_valid && rso_deadline_reached(now, fw->cmd_expires_us)) {
            fw->cmd_valid = false; /* expired command: hold zero velocity, stay ACTIVE */
        }
    }

    float target[RSO_WHEEL_COUNT] = {0.0f, 0.0f};
    if (fw->state == RSO_FW_ACTIVE && fw->cmd_valid) {
        target[RSO_WHEEL_LEFT] = fw->cmd_rad_s[RSO_WHEEL_LEFT];
        target[RSO_WHEEL_RIGHT] = fw->cmd_rad_s[RSO_WHEEL_RIGHT];
    }
    bool drive = fw->state == RSO_FW_ACTIVE || fw->state == RSO_FW_STOPPING;
    float duty[RSO_WHEEL_COUNT];
    for (unsigned w = 0; w < RSO_WHEEL_COUNT; ++w) {
        duty[w] = rso_wheel_control(&fw->wheel[w], target[w], drive, dt_s, now);
    }
    check_wheel_faults(fw);

    if (fw->state == RSO_FW_STOPPING) {
        /* Plausibility, not speed alone: a frozen encoder reads 0 rad/s while the PI still
         * drives. "Stopped" requires zero setpoints, low measured speed AND near-zero duty on
         * both wheels, continuously for RSO_FW_STOP_SETTLE_US. Otherwise the stall detector or
         * the stop timeout latches a fault. */
        bool settled = true;
        for (unsigned w = 0; w < RSO_WHEEL_COUNT; ++w) {
            const rso_wheel_t *wh = &fw->wheel[w];
            settled = settled && wh->setpoint_rad_s == 0.0f &&
                      fabsf(wh->measured_rad_s) < fw->cfg.stop_speed_rad_s &&
                      fabsf(wh->duty) <= 2.0f * wh->cfg.ff_deadband;
        }
        if (!settled) {
            fw->stop_settled = false;
        } else if (!fw->stop_settled) {
            fw->stop_settled = true;
            fw->stop_settled_since_us = now;
        }
        if (fw->stop_settled &&
            rso_elapsed_us(now, fw->stop_settled_since_us) >= RSO_FW_STOP_SETTLE_US) {
            fw->state = fw->stop_target;
        } else if (rso_elapsed_us(now, fw->stopping_since_us) > fw->cfg.stop_timeout_us) {
            latch(fw, RSO_FAULT_STOP_TIMEOUT);
            fw->state = RSO_FW_FAULT_LATCHED;
        }
    }

    drive = fw->state == RSO_FW_ACTIVE || fw->state == RSO_FW_STOPPING;
    if (drive) {
        fw->hal.motor_set(fw->hal.ctx, RSO_WHEEL_LEFT, duty[RSO_WHEEL_LEFT]);
        fw->hal.motor_set(fw->hal.ctx, RSO_WHEEL_RIGHT, duty[RSO_WHEEL_RIGHT]);
        fw->hal.motor_enable(fw->hal.ctx, true);
    } else {
        for (unsigned w = 0; w < RSO_WHEEL_COUNT; ++w) {
            (void)rso_wheel_control(&fw->wheel[w], 0.0f, false, dt_s, now); /* reset loops */
        }
        cut_drive(fw);
    }

    if (rso_deadline_reached(now, fw->next_telemetry_us)) {
        send_telemetry(fw, now);
        fw->next_telemetry_us = now + (uint32_t)fw->cfg.telemetry_period_ms * US_PER_MS;
    }
    if (rso_deadline_reached(now, fw->next_diag_us)) {
        send_diag(fw);
        fw->next_diag_us = now + (uint32_t)fw->cfg.diag_period_ms * US_PER_MS;
    }
    if (fw->hal.hw_watchdog_kick != NULL) {
        fw->hal.hw_watchdog_kick(fw->hal.ctx);
    }
    drain_tx(fw);
    const uint32_t exec_us = rso_elapsed_us(now_us(fw), now);
    if (exec_us > fw->counters.max_loop_us) {
        fw->counters.max_loop_us = sat16(exec_us);
    }
}

bool rso_fw_init(rso_fw_t *fw, const rso_hal_t *hal, const rso_fw_config_t *cfg)
{
    if (fw == NULL) {
        return false;
    }
    memset(fw, 0, sizeof *fw);
    rso_decoder_init(&fw->rx);
    rso_txq_init(&fw->tx);
    fw->state = RSO_FW_BOOT;
    if (!rso_hal_valid(hal)) {
        fw->valid = false; /* cannot even command the driver: refuse to run */
        return false;
    }
    fw->hal = *hal;
    cut_drive(fw); /* safe default before anything else */
    fw->valid = true;
    const bool cfg_ok = rso_fw_config_valid(cfg);
    rso_fw_default_config(&fw->cfg);
    if (cfg_ok) {
        fw->cfg = *cfg;
    }
    fw->compiled = fw->cfg;
    bool ok = cfg_ok;
    for (unsigned w = 0; w < RSO_WHEEL_COUNT; ++w) {
        ok = rso_wheel_init(&fw->wheel[w], &fw->cfg.wheel[w]) && ok;
    }
    if (!ok) {
        fw->fault_flags |= RSO_FAULT_BIT(RSO_FAULT_CONFIG_INVALID);
        fw->state = RSO_FW_FAULT_LATCHED;
        return false;
    }
    return true;
}
