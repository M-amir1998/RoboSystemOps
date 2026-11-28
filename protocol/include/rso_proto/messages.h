/* Typed messages of protocol v1. Every message has a fixed payload size; decode rejects any other
 * length. Codecs are structural only: range and state checks belong to the receiver (the firmware
 * safety state machine or the host transport client). Values are fixed-point integers, so NaN/Inf
 * cannot be expressed on the wire.
 *
 * Direction: H2F = host -> firmware, F2H = firmware -> host. */
#ifndef RSO_PROTO_MESSAGES_H
#define RSO_PROTO_MESSAGES_H

#include <stdbool.h>
#include <stdint.h>

#include "rso_proto/wire.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    /* H2F */
    RSO_MSG_HELLO = 0x01,        /* start a new session (discards old session state)    */
    RSO_MSG_ARM = 0x02,          /* request ACTIVE (explicit operator authorization)    */
    RSO_MSG_DISARM = 0x03,       /* request DISARMED (accepted from any session)        */
    RSO_MSG_CLEAR_FAULTS = 0x04, /* clear latched faults (stays DISARMED)               */
    RSO_MSG_ESTOP = 0x05,        /* software stop request (latched; accepted always)    */
    RSO_MSG_WHEEL_CMD = 0x10,    /* wheel velocity setpoints with time-to-live          */
    RSO_MSG_HEARTBEAT = 0x11,    /* host liveness                                       */
    RSO_MSG_CONFIG_SET = 0x20,   /* lower limits / timeouts while DISARMED              */
    /* F2H */
    RSO_MSG_HELLO_ACK = 0x81,
    RSO_MSG_ACK = 0x82,
    RSO_MSG_TELEMETRY = 0x90,
    RSO_MSG_DIAG = 0x91,
    RSO_MSG_FAULT_EVENT = 0x92
} rso_msg_type_t;

/* ACK result codes (also used by the host to report rejections). */
typedef enum {
    RSO_ACK_OK = 0,
    RSO_ACK_BAD_SESSION = 1,
    RSO_ACK_BAD_STATE = 2,
    RSO_ACK_FAULT_ACTIVE = 3,
    RSO_ACK_OUT_OF_RANGE = 4,
    RSO_ACK_STALE_SEQ = 5,
    RSO_ACK_NO_HEARTBEAT = 6,
    RSO_ACK_UNSUPPORTED = 7
} rso_ack_result_t;

typedef struct {
    uint32_t host_nonce;
    uint8_t version;
} rso_msg_hello_t; /* 5 bytes */

typedef struct {
    uint32_t session_id;
} rso_msg_session_t; /* 4 bytes: ARM, DISARM, CLEAR_FAULTS */

typedef struct {
    uint8_t reason;
} rso_msg_estop_t; /* 1 byte */

typedef struct {
    uint32_t session_id;
    int32_t left_mrad_s;
    int32_t right_mrad_s;
    uint16_t ttl_ms;
} rso_msg_wheel_cmd_t; /* 14 bytes */

typedef struct {
    uint32_t session_id;
    uint32_t host_time_ms; /* diagnostic only: never compared with firmware time */
} rso_msg_heartbeat_t;     /* 8 bytes */

typedef struct {
    uint32_t session_id;
    uint16_t command_timeout_ms;
    int32_t max_wheel_mrad_s;
} rso_msg_config_set_t; /* 10 bytes */

typedef struct {
    uint32_t session_id;
    uint32_t host_nonce; /* echoed */
    uint8_t proto_version;
    uint8_t fw_major;
    uint8_t fw_minor;
    uint8_t fw_patch;
    uint16_t command_timeout_ms;
    int32_t max_wheel_mrad_s;
    uint16_t control_period_us;
} rso_msg_hello_ack_t; /* 20 bytes */

typedef struct {
    uint8_t acked_type;
    uint16_t acked_seq;
    uint8_t result; /* rso_ack_result_t */
} rso_msg_ack_t;    /* 4 bytes */

typedef struct {
    uint32_t fw_time_ms;
    uint8_t state; /* rso_fw_state_t (firmware) */
    uint8_t last_stop_reason;
    uint32_t fault_flags;
    int32_t left_pos_ticks; /* wrapping; difference with rso_wrap_diff_u32 semantics */
    int32_t right_pos_ticks;
    int32_t left_vel_mrad_s;
    int32_t right_vel_mrad_s;
    int16_t left_duty_permille;
    int16_t right_duty_permille;
    uint16_t last_cmd_seq;
    uint16_t cmd_age_ms; /* age of the applied command at firmware, saturating at 0xFFFF */
} rso_msg_telemetry_t;   /* 34 bytes */

typedef struct {
    uint32_t rx_packets;
    uint32_t rx_crc_errors;
    uint32_t rx_framing_errors; /* COBS + oversize + short + length + version */
    uint32_t rx_rejected;       /* valid frames refused: session, sequence, range, state */
    uint16_t watchdog_trips;
    uint16_t loop_overruns;
    uint16_t max_loop_us;
    uint16_t tx_dropped;
} rso_msg_diag_t; /* 24 bytes */

typedef struct {
    uint32_t fw_time_ms;
    uint8_t state;
    uint32_t fault_flags;
    uint8_t fault_code;  /* the newly latched fault bit index */
} rso_msg_fault_event_t; /* 10 bytes */

/* Expected payload size for a message type, or -1 for an unknown type. */
int rso_msg_payload_size(uint8_t type);

/* Encoders fill type/len/payload/version; the caller sets seq. */
void rso_msg_hello_encode(const rso_msg_hello_t *m, rso_packet_t *p);
void rso_msg_session_encode(uint8_t type, const rso_msg_session_t *m, rso_packet_t *p);
void rso_msg_estop_encode(const rso_msg_estop_t *m, rso_packet_t *p);
void rso_msg_wheel_cmd_encode(const rso_msg_wheel_cmd_t *m, rso_packet_t *p);
void rso_msg_heartbeat_encode(const rso_msg_heartbeat_t *m, rso_packet_t *p);
void rso_msg_config_set_encode(const rso_msg_config_set_t *m, rso_packet_t *p);
void rso_msg_hello_ack_encode(const rso_msg_hello_ack_t *m, rso_packet_t *p);
void rso_msg_ack_encode(const rso_msg_ack_t *m, rso_packet_t *p);
void rso_msg_telemetry_encode(const rso_msg_telemetry_t *m, rso_packet_t *p);
void rso_msg_diag_encode(const rso_msg_diag_t *m, rso_packet_t *p);
void rso_msg_fault_event_encode(const rso_msg_fault_event_t *m, rso_packet_t *p);

/* Decoders return false if the type or payload length does not match. */
bool rso_msg_hello_decode(const rso_packet_t *p, rso_msg_hello_t *m);
bool rso_msg_session_decode(const rso_packet_t *p, rso_msg_session_t *m);
bool rso_msg_estop_decode(const rso_packet_t *p, rso_msg_estop_t *m);
bool rso_msg_wheel_cmd_decode(const rso_packet_t *p, rso_msg_wheel_cmd_t *m);
bool rso_msg_heartbeat_decode(const rso_packet_t *p, rso_msg_heartbeat_t *m);
bool rso_msg_config_set_decode(const rso_packet_t *p, rso_msg_config_set_t *m);
bool rso_msg_hello_ack_decode(const rso_packet_t *p, rso_msg_hello_ack_t *m);
bool rso_msg_ack_decode(const rso_packet_t *p, rso_msg_ack_t *m);
bool rso_msg_telemetry_decode(const rso_packet_t *p, rso_msg_telemetry_t *m);
bool rso_msg_diag_decode(const rso_packet_t *p, rso_msg_diag_t *m);
bool rso_msg_fault_event_decode(const rso_packet_t *p, rso_msg_fault_event_t *m);

#ifdef __cplusplus
}
#endif

#endif /* RSO_PROTO_MESSAGES_H */
