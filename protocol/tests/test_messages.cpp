// Cross-implementation check: frames produced by the Python reference implementation
// (python/robosystemops/protocol.py) must decode to the same fields here, and the C encoders must
// reproduce the exact same bytes.
#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <vector>

#include "golden_vectors.inc"
#include "rso_proto/messages.h"

namespace {

using Fields = std::vector<std::int64_t>;

rso_packet_t decode_frame(const std::vector<std::uint8_t>& frame) {
  rso_decoder_t d;
  rso_decoder_init(&d);
  rso_packet_t p{};
  rso_dec_result_t last = RSO_DEC_NONE;
  for (std::uint8_t b : frame) last = rso_decoder_feed(&d, b, &p);
  EXPECT_EQ(last, RSO_DEC_PACKET);
  return p;
}

// Decode with the typed C decoder and return the fields in the canonical (Python) order; also
// re-encode from the typed struct into `reencoded`.
Fields typed_fields(const rso_packet_t& p, rso_packet_t& reencoded) {
  switch (p.type) {
    case RSO_MSG_HELLO: {
      rso_msg_hello_t m;
      EXPECT_TRUE(rso_msg_hello_decode(&p, &m));
      rso_msg_hello_encode(&m, &reencoded);
      return {m.host_nonce, m.version};
    }
    case RSO_MSG_ARM:
    case RSO_MSG_DISARM:
    case RSO_MSG_CLEAR_FAULTS: {
      rso_msg_session_t m;
      EXPECT_TRUE(rso_msg_session_decode(&p, &m));
      rso_msg_session_encode(p.type, &m, &reencoded);
      return {m.session_id};
    }
    case RSO_MSG_ESTOP: {
      rso_msg_estop_t m;
      EXPECT_TRUE(rso_msg_estop_decode(&p, &m));
      rso_msg_estop_encode(&m, &reencoded);
      return {m.reason};
    }
    case RSO_MSG_WHEEL_CMD: {
      rso_msg_wheel_cmd_t m;
      EXPECT_TRUE(rso_msg_wheel_cmd_decode(&p, &m));
      rso_msg_wheel_cmd_encode(&m, &reencoded);
      return {m.session_id, m.left_mrad_s, m.right_mrad_s, m.ttl_ms};
    }
    case RSO_MSG_HEARTBEAT: {
      rso_msg_heartbeat_t m;
      EXPECT_TRUE(rso_msg_heartbeat_decode(&p, &m));
      rso_msg_heartbeat_encode(&m, &reencoded);
      return {m.session_id, m.host_time_ms};
    }
    case RSO_MSG_CONFIG_SET: {
      rso_msg_config_set_t m;
      EXPECT_TRUE(rso_msg_config_set_decode(&p, &m));
      rso_msg_config_set_encode(&m, &reencoded);
      return {m.session_id, m.command_timeout_ms, m.max_wheel_mrad_s};
    }
    case RSO_MSG_HELLO_ACK: {
      rso_msg_hello_ack_t m;
      EXPECT_TRUE(rso_msg_hello_ack_decode(&p, &m));
      rso_msg_hello_ack_encode(&m, &reencoded);
      return {m.session_id,         m.host_nonce,       m.proto_version,
              m.fw_major,           m.fw_minor,         m.fw_patch,
              m.command_timeout_ms, m.max_wheel_mrad_s, m.control_period_us};
    }
    case RSO_MSG_ACK: {
      rso_msg_ack_t m;
      EXPECT_TRUE(rso_msg_ack_decode(&p, &m));
      rso_msg_ack_encode(&m, &reencoded);
      return {m.acked_type, m.acked_seq, m.result};
    }
    case RSO_MSG_TELEMETRY: {
      rso_msg_telemetry_t m;
      EXPECT_TRUE(rso_msg_telemetry_decode(&p, &m));
      rso_msg_telemetry_encode(&m, &reencoded);
      return {m.fw_time_ms,         m.state,
              m.last_stop_reason,   m.fault_flags,
              m.left_pos_ticks,     m.right_pos_ticks,
              m.left_vel_mrad_s,    m.right_vel_mrad_s,
              m.left_duty_permille, m.right_duty_permille,
              m.last_cmd_seq,       m.cmd_age_ms};
    }
    case RSO_MSG_DIAG: {
      rso_msg_diag_t m;
      EXPECT_TRUE(rso_msg_diag_decode(&p, &m));
      rso_msg_diag_encode(&m, &reencoded);
      return {m.rx_packets,     m.rx_crc_errors, m.rx_framing_errors, m.rx_rejected,
              m.watchdog_trips, m.loop_overruns, m.max_loop_us,       m.tx_dropped};
    }
    case RSO_MSG_FAULT_EVENT: {
      rso_msg_fault_event_t m;
      EXPECT_TRUE(rso_msg_fault_event_decode(&p, &m));
      rso_msg_fault_event_encode(&m, &reencoded);
      return {m.fw_time_ms, m.state, m.fault_flags, m.fault_code};
    }
    default:
      ADD_FAILURE() << "unknown type " << int(p.type);
      return {};
  }
}

}  // namespace

TEST(Messages, GoldenVectorsMatchPythonReferenceImplementation) {
  ASSERT_GE(golden::kMessages.size(), 13u);
  for (const auto& g : golden::kMessages) {
    SCOPED_TRACE(g.name);
    const rso_packet_t p = decode_frame(g.frame);
    EXPECT_EQ(p.type, g.type);
    EXPECT_EQ(p.seq, g.seq);
    EXPECT_EQ(static_cast<int>(p.len), rso_msg_payload_size(p.type));
    rso_packet_t again{};
    EXPECT_EQ(typed_fields(p, again), g.fields);
    again.seq = g.seq;
    std::vector<std::uint8_t> frame(RSO_MAX_FRAME);
    frame.resize(rso_frame_encode(&again, frame.data(), frame.size()));
    EXPECT_EQ(frame, g.frame) << "C encoder must reproduce the reference bytes";
  }
}

TEST(Messages, EveryTypeHasAGoldenVector) {
  for (int t : {0x01, 0x02, 0x03, 0x04, 0x05, 0x10, 0x11, 0x20, 0x81, 0x82, 0x90, 0x91, 0x92}) {
    bool found = false;
    for (const auto& g : golden::kMessages) found = found || g.type == t;
    EXPECT_TRUE(found) << "type 0x" << std::hex << t;
    EXPECT_GT(rso_msg_payload_size(static_cast<std::uint8_t>(t)), 0);
    EXPECT_LE(rso_msg_payload_size(static_cast<std::uint8_t>(t)),
              static_cast<int>(RSO_MAX_PAYLOAD));
  }
  EXPECT_EQ(rso_msg_payload_size(0x7F), -1);
}

TEST(Messages, EveryEncoderWritesExactlyTheTabulatedSize) {
  rso_packet_t p{};
  auto check = [&](std::uint8_t type) {
    EXPECT_EQ(p.type, type);
    EXPECT_EQ(static_cast<int>(p.len), rso_msg_payload_size(type))
        << "type 0x" << std::hex << int(type);
  };
  rso_msg_hello_t a{};
  rso_msg_hello_encode(&a, &p);
  check(RSO_MSG_HELLO);
  rso_msg_session_t b{};
  for (std::uint8_t t : {std::uint8_t{RSO_MSG_ARM}, std::uint8_t{RSO_MSG_DISARM},
                         std::uint8_t{RSO_MSG_CLEAR_FAULTS}}) {
    rso_msg_session_encode(t, &b, &p);
    check(t);
  }
  rso_msg_estop_t c{};
  rso_msg_estop_encode(&c, &p);
  check(RSO_MSG_ESTOP);
  rso_msg_wheel_cmd_t d{};
  rso_msg_wheel_cmd_encode(&d, &p);
  check(RSO_MSG_WHEEL_CMD);
  rso_msg_heartbeat_t e{};
  rso_msg_heartbeat_encode(&e, &p);
  check(RSO_MSG_HEARTBEAT);
  rso_msg_config_set_t f{};
  rso_msg_config_set_encode(&f, &p);
  check(RSO_MSG_CONFIG_SET);
  rso_msg_hello_ack_t g{};
  rso_msg_hello_ack_encode(&g, &p);
  check(RSO_MSG_HELLO_ACK);
  rso_msg_ack_t h{};
  rso_msg_ack_encode(&h, &p);
  check(RSO_MSG_ACK);
  rso_msg_telemetry_t i{};
  rso_msg_telemetry_encode(&i, &p);
  check(RSO_MSG_TELEMETRY);
  rso_msg_diag_t j{};
  rso_msg_diag_encode(&j, &p);
  check(RSO_MSG_DIAG);
  rso_msg_fault_event_t k{};
  rso_msg_fault_event_encode(&k, &p);
  check(RSO_MSG_FAULT_EVENT);
}

TEST(Messages, DecodersRejectWrongTypeAndLength) {
  rso_msg_wheel_cmd_t cmd{1, 100, -100, 150};
  rso_packet_t p{};
  rso_msg_wheel_cmd_encode(&cmd, &p);
  rso_msg_heartbeat_t hb;
  EXPECT_FALSE(rso_msg_heartbeat_decode(&p, &hb)) << "wrong type";
  p.len = 13;
  rso_msg_wheel_cmd_t out;
  EXPECT_FALSE(rso_msg_wheel_cmd_decode(&p, &out)) << "short payload";
  p.len = 15;
  EXPECT_FALSE(rso_msg_wheel_cmd_decode(&p, &out)) << "long payload";
  p.len = 14;
  EXPECT_TRUE(rso_msg_wheel_cmd_decode(&p, &out));
  EXPECT_FALSE(rso_msg_wheel_cmd_decode(nullptr, &out));
  rso_msg_session_t s;
  EXPECT_FALSE(rso_msg_session_decode(&p, &s)) << "session decoder only for ARM/DISARM/CLEAR";
}

TEST(Messages, SignedExtremesRoundTrip) {
  rso_msg_telemetry_t t{};
  t.left_pos_ticks = INT32_MIN;
  t.right_pos_ticks = INT32_MAX;
  t.left_duty_permille = INT16_MIN;
  t.right_duty_permille = INT16_MAX;
  rso_packet_t p{};
  rso_msg_telemetry_encode(&t, &p);
  rso_msg_telemetry_t u{};
  ASSERT_TRUE(rso_msg_telemetry_decode(&p, &u));
  EXPECT_EQ(u.left_pos_ticks, INT32_MIN);
  EXPECT_EQ(u.right_pos_ticks, INT32_MAX);
  EXPECT_EQ(u.left_duty_permille, INT16_MIN);
  EXPECT_EQ(u.right_duty_permille, INT16_MAX);
}
