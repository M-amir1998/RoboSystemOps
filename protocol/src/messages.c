#include "rso_proto/messages.h"

#include <string.h>

int rso_msg_payload_size(uint8_t type)
{
    switch (type) {
    case RSO_MSG_HELLO:
        return 5;
    case RSO_MSG_ARM:
    case RSO_MSG_DISARM:
    case RSO_MSG_CLEAR_FAULTS:
        return 4;
    case RSO_MSG_ESTOP:
        return 1;
    case RSO_MSG_WHEEL_CMD:
        return 14;
    case RSO_MSG_HEARTBEAT:
        return 8;
    case RSO_MSG_CONFIG_SET:
        return 10;
    case RSO_MSG_HELLO_ACK:
        return 20;
    case RSO_MSG_ACK:
        return 4;
    case RSO_MSG_TELEMETRY:
        return 34;
    case RSO_MSG_DIAG:
        return 24;
    case RSO_MSG_FAULT_EVENT:
        return 10;
    default:
        return -1;
    }
}

/* ---- cursor helpers ---------------------------------------------------------------------- */
typedef struct {
    uint8_t *p;
    size_t off;
} wr_t;

typedef struct {
    const uint8_t *p;
    size_t off;
} rd_t;

static void w_u8(wr_t *w, uint8_t v)
{
    w->p[w->off++] = v;
}
static void w_u16(wr_t *w, uint16_t v)
{
    rso_put_u16(&w->p[w->off], v);
    w->off += 2u;
}
static void w_u32(wr_t *w, uint32_t v)
{
    rso_put_u32(&w->p[w->off], v);
    w->off += 4u;
}
static void w_i16(wr_t *w, int16_t v)
{
    w_u16(w, rso_i16_to_u16(v));
}
static void w_i32(wr_t *w, int32_t v)
{
    w_u32(w, rso_i32_to_u32(v));
}
static uint8_t r_u8(rd_t *r)
{
    return r->p[r->off++];
}
static uint16_t r_u16(rd_t *r)
{
    const uint16_t v = rso_get_u16(&r->p[r->off]);
    r->off += 2u;
    return v;
}
static uint32_t r_u32(rd_t *r)
{
    const uint32_t v = rso_get_u32(&r->p[r->off]);
    r->off += 4u;
    return v;
}
static int16_t r_i16(rd_t *r)
{
    return rso_u16_to_i16(r_u16(r));
}
static int32_t r_i32(rd_t *r)
{
    return rso_u32_to_i32(r_u32(r));
}

static wr_t begin(rso_packet_t *p, uint8_t type)
{
    memset(p->payload, 0, sizeof p->payload);
    p->version = RSO_PROTO_VERSION;
    p->type = type;
    p->len = (uint8_t)rso_msg_payload_size(type);
    wr_t w = {p->payload, 0u};
    return w;
}

/* The payload length is what the encoder actually wrote; decode() then cross-checks it
 * against the size table, so a table/encoder mismatch cannot silently truncate frames. */
static void finish(const wr_t *w, rso_packet_t *p)
{
    p->len = (uint8_t)w->off;
}

static bool expect(const rso_packet_t *p, uint8_t type, rd_t *r)
{
    if (p == NULL || p->type != type || (int)p->len != rso_msg_payload_size(type)) {
        return false;
    }
    r->p = p->payload;
    r->off = 0u;
    return true;
}

/* ---- encoders ------------------------------------------------------------------------------ */
void rso_msg_hello_encode(const rso_msg_hello_t *m, rso_packet_t *p)
{
    wr_t w = begin(p, RSO_MSG_HELLO);
    w_u32(&w, m->host_nonce);
    w_u8(&w, m->version);
    finish(&w, p);
}

void rso_msg_session_encode(uint8_t type, const rso_msg_session_t *m, rso_packet_t *p)
{
    wr_t w = begin(p, type);
    w_u32(&w, m->session_id);
    finish(&w, p);
}

void rso_msg_estop_encode(const rso_msg_estop_t *m, rso_packet_t *p)
{
    wr_t w = begin(p, RSO_MSG_ESTOP);
    w_u8(&w, m->reason);
    finish(&w, p);
}

void rso_msg_wheel_cmd_encode(const rso_msg_wheel_cmd_t *m, rso_packet_t *p)
{
    wr_t w = begin(p, RSO_MSG_WHEEL_CMD);
    w_u32(&w, m->session_id);
    w_i32(&w, m->left_mrad_s);
    w_i32(&w, m->right_mrad_s);
    w_u16(&w, m->ttl_ms);
    finish(&w, p);
}

void rso_msg_heartbeat_encode(const rso_msg_heartbeat_t *m, rso_packet_t *p)
{
    wr_t w = begin(p, RSO_MSG_HEARTBEAT);
    w_u32(&w, m->session_id);
    w_u32(&w, m->host_time_ms);
    finish(&w, p);
}

void rso_msg_config_set_encode(const rso_msg_config_set_t *m, rso_packet_t *p)
{
    wr_t w = begin(p, RSO_MSG_CONFIG_SET);
    w_u32(&w, m->session_id);
    w_u16(&w, m->command_timeout_ms);
    w_i32(&w, m->max_wheel_mrad_s);
    finish(&w, p);
}

void rso_msg_hello_ack_encode(const rso_msg_hello_ack_t *m, rso_packet_t *p)
{
    wr_t w = begin(p, RSO_MSG_HELLO_ACK);
    w_u32(&w, m->session_id);
    w_u32(&w, m->host_nonce);
    w_u8(&w, m->proto_version);
    w_u8(&w, m->fw_major);
    w_u8(&w, m->fw_minor);
    w_u8(&w, m->fw_patch);
    w_u16(&w, m->command_timeout_ms);
    w_i32(&w, m->max_wheel_mrad_s);
    w_u16(&w, m->control_period_us);
    finish(&w, p);
}

void rso_msg_ack_encode(const rso_msg_ack_t *m, rso_packet_t *p)
{
    wr_t w = begin(p, RSO_MSG_ACK);
    w_u8(&w, m->acked_type);
    w_u16(&w, m->acked_seq);
    w_u8(&w, m->result);
    finish(&w, p);
}

void rso_msg_telemetry_encode(const rso_msg_telemetry_t *m, rso_packet_t *p)
{
    wr_t w = begin(p, RSO_MSG_TELEMETRY);
    w_u32(&w, m->fw_time_ms);
    w_u8(&w, m->state);
    w_u8(&w, m->last_stop_reason);
    w_u32(&w, m->fault_flags);
    w_i32(&w, m->left_pos_ticks);
    w_i32(&w, m->right_pos_ticks);
    w_i32(&w, m->left_vel_mrad_s);
    w_i32(&w, m->right_vel_mrad_s);
    w_i16(&w, m->left_duty_permille);
    w_i16(&w, m->right_duty_permille);
    w_u16(&w, m->last_cmd_seq);
    w_u16(&w, m->cmd_age_ms);
    finish(&w, p);
}

void rso_msg_diag_encode(const rso_msg_diag_t *m, rso_packet_t *p)
{
    wr_t w = begin(p, RSO_MSG_DIAG);
    w_u32(&w, m->rx_packets);
    w_u32(&w, m->rx_crc_errors);
    w_u32(&w, m->rx_framing_errors);
    w_u32(&w, m->rx_rejected);
    w_u16(&w, m->watchdog_trips);
    w_u16(&w, m->loop_overruns);
    w_u16(&w, m->max_loop_us);
    w_u16(&w, m->tx_dropped);
    finish(&w, p);
}

void rso_msg_fault_event_encode(const rso_msg_fault_event_t *m, rso_packet_t *p)
{
    wr_t w = begin(p, RSO_MSG_FAULT_EVENT);
    w_u32(&w, m->fw_time_ms);
    w_u8(&w, m->state);
    w_u32(&w, m->fault_flags);
    w_u8(&w, m->fault_code);
    finish(&w, p);
}

/* ---- decoders ------------------------------------------------------------------------------ */
bool rso_msg_hello_decode(const rso_packet_t *p, rso_msg_hello_t *m)
{
    rd_t r;
    if (m == NULL || !expect(p, RSO_MSG_HELLO, &r)) {
        return false;
    }
    m->host_nonce = r_u32(&r);
    m->version = r_u8(&r);
    return true;
}

bool rso_msg_session_decode(const rso_packet_t *p, rso_msg_session_t *m)
{
    rd_t r;
    if (m == NULL || p == NULL ||
        (p->type != RSO_MSG_ARM && p->type != RSO_MSG_DISARM && p->type != RSO_MSG_CLEAR_FAULTS) ||
        !expect(p, p->type, &r)) {
        return false;
    }
    m->session_id = r_u32(&r);
    return true;
}

bool rso_msg_estop_decode(const rso_packet_t *p, rso_msg_estop_t *m)
{
    rd_t r;
    if (m == NULL || !expect(p, RSO_MSG_ESTOP, &r)) {
        return false;
    }
    m->reason = r_u8(&r);
    return true;
}

bool rso_msg_wheel_cmd_decode(const rso_packet_t *p, rso_msg_wheel_cmd_t *m)
{
    rd_t r;
    if (m == NULL || !expect(p, RSO_MSG_WHEEL_CMD, &r)) {
        return false;
    }
    m->session_id = r_u32(&r);
    m->left_mrad_s = r_i32(&r);
    m->right_mrad_s = r_i32(&r);
    m->ttl_ms = r_u16(&r);
    return true;
}

bool rso_msg_heartbeat_decode(const rso_packet_t *p, rso_msg_heartbeat_t *m)
{
    rd_t r;
    if (m == NULL || !expect(p, RSO_MSG_HEARTBEAT, &r)) {
        return false;
    }
    m->session_id = r_u32(&r);
    m->host_time_ms = r_u32(&r);
    return true;
}

bool rso_msg_config_set_decode(const rso_packet_t *p, rso_msg_config_set_t *m)
{
    rd_t r;
    if (m == NULL || !expect(p, RSO_MSG_CONFIG_SET, &r)) {
        return false;
    }
    m->session_id = r_u32(&r);
    m->command_timeout_ms = r_u16(&r);
    m->max_wheel_mrad_s = r_i32(&r);
    return true;
}

bool rso_msg_hello_ack_decode(const rso_packet_t *p, rso_msg_hello_ack_t *m)
{
    rd_t r;
    if (m == NULL || !expect(p, RSO_MSG_HELLO_ACK, &r)) {
        return false;
    }
    m->session_id = r_u32(&r);
    m->host_nonce = r_u32(&r);
    m->proto_version = r_u8(&r);
    m->fw_major = r_u8(&r);
    m->fw_minor = r_u8(&r);
    m->fw_patch = r_u8(&r);
    m->command_timeout_ms = r_u16(&r);
    m->max_wheel_mrad_s = r_i32(&r);
    m->control_period_us = r_u16(&r);
    return true;
}

bool rso_msg_ack_decode(const rso_packet_t *p, rso_msg_ack_t *m)
{
    rd_t r;
    if (m == NULL || !expect(p, RSO_MSG_ACK, &r)) {
        return false;
    }
    m->acked_type = r_u8(&r);
    m->acked_seq = r_u16(&r);
    m->result = r_u8(&r);
    return true;
}

bool rso_msg_telemetry_decode(const rso_packet_t *p, rso_msg_telemetry_t *m)
{
    rd_t r;
    if (m == NULL || !expect(p, RSO_MSG_TELEMETRY, &r)) {
        return false;
    }
    m->fw_time_ms = r_u32(&r);
    m->state = r_u8(&r);
    m->last_stop_reason = r_u8(&r);
    m->fault_flags = r_u32(&r);
    m->left_pos_ticks = r_i32(&r);
    m->right_pos_ticks = r_i32(&r);
    m->left_vel_mrad_s = r_i32(&r);
    m->right_vel_mrad_s = r_i32(&r);
    m->left_duty_permille = r_i16(&r);
    m->right_duty_permille = r_i16(&r);
    m->last_cmd_seq = r_u16(&r);
    m->cmd_age_ms = r_u16(&r);
    return true;
}

bool rso_msg_diag_decode(const rso_packet_t *p, rso_msg_diag_t *m)
{
    rd_t r;
    if (m == NULL || !expect(p, RSO_MSG_DIAG, &r)) {
        return false;
    }
    m->rx_packets = r_u32(&r);
    m->rx_crc_errors = r_u32(&r);
    m->rx_framing_errors = r_u32(&r);
    m->rx_rejected = r_u32(&r);
    m->watchdog_trips = r_u16(&r);
    m->loop_overruns = r_u16(&r);
    m->max_loop_us = r_u16(&r);
    m->tx_dropped = r_u16(&r);
    return true;
}

bool rso_msg_fault_event_decode(const rso_packet_t *p, rso_msg_fault_event_t *m)
{
    rd_t r;
    if (m == NULL || !expect(p, RSO_MSG_FAULT_EVENT, &r)) {
        return false;
    }
    m->fw_time_ms = r_u32(&r);
    m->state = r_u8(&r);
    m->fault_flags = r_u32(&r);
    m->fault_code = r_u8(&r);
    return true;
}
