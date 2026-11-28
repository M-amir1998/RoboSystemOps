// Test harness for the firmware application core: talks to the real firmware through the wire
// protocol and the fake HAL. Wheels are ideal (encoder follows the ramped setpoint while the
// drive is enabled) unless a test freezes a wheel or injects residual motion.
#pragma once

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

#include "rso_fw/firmware.h"
#include "rso_hal/fake_hal.h"
#include "rso_proto/messages.h"

namespace fwtest {

constexpr uint32_t kPeriodUs = RSO_P_CONTROL_PERIOD_US;

class Harness {
 public:
  explicit Harness(uint32_t start_us = 1'000'000u, const rso_fw_config_t* cfg = nullptr,
                   bool pre_energize = false) {
    rso_fake_hal_init(&fake, &hal);
    fake.now_us = start_us;
    if (pre_energize) {  // a driver left energized by a previous run / reset
      fake.motors_enabled = true;
      fake.duty_register[0] = fake.duty_register[1] = 0.5f;
      fake.duty[0] = fake.duty[1] = 0.5f;
    }
    rso_fw_config_t c;
    rso_fw_default_config(&c);
    ok = rso_fw_init(&fw, &hal, cfg ? cfg : &c);
  }

  // Advance n control periods (clock advances after each step).
  void step(int n = 1) {
    for (int i = 0; i < n; ++i) {
      rso_fw_step(&fw);
      collect();
      for (int w = 0; w < 2; ++w) {
        if (!freeze_encoder && !freeze[w] && fake.motors_enabled) {
          ticks[w] += fw.wheel[w].setpoint_rad_s * (kPeriodUs * 1e-6) / RSO_P_RAD_PER_TICK;
        }
        ticks[w] += residual_rad_s[w] * (kPeriodUs * 1e-6) / RSO_P_RAD_PER_TICK;
        fake.encoder_raw[w] = static_cast<uint16_t>(
            static_cast<uint64_t>(static_cast<int64_t>(std::floor(ticks[w]))) & 0xFFFFu);
      }
      fake.now_us += kPeriodUs;
    }
  }
  void advance_ms(uint32_t ms) { step(static_cast<int>(ms * 1000u / kPeriodUs)); }

  uint16_t send(rso_packet_t& p, std::optional<uint16_t> seq = std::nullopt) {
    p.seq = seq.value_or(host_seq++);
    uint8_t frame[RSO_MAX_FRAME];
    const size_t n = rso_frame_encode(&p, frame, sizeof frame);
    rso_fw_rx(&fw, frame, n);
    collect();
    return p.seq;
  }
  void send_raw(const std::vector<uint8_t>& bytes) {
    rso_fw_rx(&fw, bytes.data(), bytes.size());
    collect();
  }

  uint32_t hello(uint32_t nonce = 0xABCD1234u, uint8_t version = RSO_PROTO_VERSION) {
    const std::size_t mark = rx.size();
    rso_msg_hello_t m{nonce, version};
    rso_packet_t p;
    rso_msg_hello_encode(&m, &p);
    last_seq = send(p);
    for (std::size_t i = mark; i < rx.size(); ++i) {
      rso_msg_hello_ack_t a;
      if (rso_msg_hello_ack_decode(&rx[i], &a)) {
        EXPECT_EQ(a.host_nonce, nonce);
        session = a.session_id;
        last_hello_ack = a;
        return a.session_id;
      }
    }
    if (version == RSO_PROTO_VERSION) ADD_FAILURE() << "no HELLO_ACK";
    return 0;
  }
  // Sends a control message and returns the result of the ONE ACK carrying its sequence number.
  uint8_t session_msg(uint8_t type, std::optional<uint32_t> sid = std::nullopt) {
    rso_msg_session_t m{sid.value_or(session)};
    rso_packet_t p;
    rso_msg_session_encode(type, &m, &p);
    const std::size_t mark = rx.size();
    last_seq = send(p);
    return ack_for(type, last_seq, mark);
  }
  uint8_t arm(std::optional<uint32_t> sid = std::nullopt) { return session_msg(RSO_MSG_ARM, sid); }
  uint8_t disarm(std::optional<uint32_t> sid = std::nullopt) {
    return session_msg(RSO_MSG_DISARM, sid);
  }
  uint8_t clear() { return session_msg(RSO_MSG_CLEAR_FAULTS); }
  void heartbeat(std::optional<uint32_t> sid = std::nullopt) {
    rso_msg_heartbeat_t m{sid.value_or(session), 0};
    rso_packet_t p;
    rso_msg_heartbeat_encode(&m, &p);
    send(p);
  }
  void cmd(int32_t l, int32_t r, uint16_t ttl = 150, std::optional<uint16_t> seq = std::nullopt,
           std::optional<uint32_t> sid = std::nullopt) {
    rso_msg_wheel_cmd_t m{sid.value_or(session), l, r, ttl};
    rso_packet_t p;
    rso_msg_wheel_cmd_encode(&m, &p);
    send(p, seq);
  }
  void estop() {
    rso_msg_estop_t m{1};
    rso_packet_t p;
    rso_msg_estop_encode(&m, &p);
    send(p);
  }
  uint8_t config_set(uint16_t timeout_ms, int32_t max_mrad_s) {
    rso_msg_config_set_t m{session, timeout_ms, max_mrad_s};
    rso_packet_t p;
    rso_msg_config_set_encode(&m, &p);
    const std::size_t mark = rx.size();
    last_seq = send(p);
    return ack_for(RSO_MSG_CONFIG_SET, last_seq, mark);
  }
  // Stream commands every 20 ms for `ms` (host behaving normally).
  void drive_ms(int32_t l, int32_t r, uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += kPeriodUs / 1000u * 4u) {
      cmd(l, r);
      step(4);
    }
  }
  void connect_and_arm() {
    step();
    hello();
    ASSERT_EQ(arm(), RSO_ACK_OK);
  }

  // Exactly one ACK for (type, seq) received after `since`; anything else is a test failure.
  uint8_t ack_for(uint8_t type, uint16_t seq, std::size_t since) {
    int matches = 0;
    uint8_t result = 0xFF;
    for (std::size_t i = since; i < rx.size(); ++i) {
      rso_msg_ack_t a;
      if (rso_msg_ack_decode(&rx[i], &a) && a.acked_type == type && a.acked_seq == seq) {
        ++matches;
        result = a.result;
      }
    }
    if (matches != 1) {
      ADD_FAILURE() << "expected exactly one ACK for type " << int(type) << " seq " << seq
                    << ", got " << matches;
    }
    return result;
  }
  std::optional<rso_msg_telemetry_t> last_telemetry() {
    for (auto it = rx.rbegin(); it != rx.rend(); ++it) {
      rso_msg_telemetry_t t;
      if (rso_msg_telemetry_decode(&*it, &t)) return t;
    }
    return std::nullopt;
  }
  std::vector<rso_msg_telemetry_t> telemetry_since(std::size_t mark) {
    std::vector<rso_msg_telemetry_t> out;
    for (std::size_t i = mark; i < rx.size(); ++i) {
      rso_msg_telemetry_t t;
      if (rso_msg_telemetry_decode(&rx[i], &t)) out.push_back(t);
    }
    return out;
  }
  int count_type(uint8_t type, std::size_t since = 0) const {
    int n = 0;
    for (std::size_t i = since; i < rx.size(); ++i) n += rx[i].type == type ? 1 : 0;
    return n;
  }
  std::vector<rso_msg_fault_event_t> fault_events() {
    std::vector<rso_msg_fault_event_t> out;
    for (auto& p : rx) {
      rso_msg_fault_event_t e;
      if (rso_msg_fault_event_decode(&p, &e)) out.push_back(e);
    }
    return out;
  }
  rso_fw_state_t state() const { return fw.state; }
  bool has_fault(unsigned bit) const { return (fw.fault_flags & RSO_FAULT_BIT(bit)) != 0u; }

  rso_fake_hal_t fake{};
  rso_hal_t hal{};
  rso_fw_t fw{};
  bool ok{false};
  uint32_t session{0};
  uint16_t host_seq{1};
  uint16_t last_seq{0};
  std::optional<rso_msg_hello_ack_t> last_hello_ack{};
  bool freeze_encoder{false};      // both wheels
  bool freeze[2]{false, false};    // per wheel
  double residual_rad_s[2]{0, 0};  // extra motion independent of the drive (e.g. coasting)
  double ticks[2]{0.0, 0.0};
  std::vector<rso_packet_t> rx;
  rso_decoder_t host_rx = [] {
    rso_decoder_t d;
    rso_decoder_init(&d);
    return d;
  }();

 private:
  void collect() {
    uint8_t buf[RSO_FAKE_TX_CAPACITY];
    const size_t n = rso_fake_hal_take_tx(&fake, buf, sizeof buf);
    for (size_t i = 0; i < n; ++i) {
      rso_packet_t p;
      if (rso_decoder_feed(&host_rx, buf[i], &p) == RSO_DEC_PACKET) rx.push_back(p);
    }
  }
};

}  // namespace fwtest
