// Host transport client against the REAL firmware core over an in-memory byte pipe, both driven
// from one simulated clock. This is host-only integration (no serial device, no MCU).
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "rso_fw/firmware.h"
#include "rso_hal/fake_hal.h"
#include "rso_host/transport_client.hpp"

using namespace rso::host;

namespace {

struct Loop : ByteSink {
  Loop() : client(*this, TransportConfig{}) {
    rso_fake_hal_init(&fake, &hal);
    fake.now_us = 1'000'000u;
    rso_fw_config_t c;
    rso_fw_default_config(&c);
    EXPECT_TRUE(rso_fw_init(&fw, &hal, &c));
  }
  void write(std::span<const std::uint8_t> bytes) override {
    if (link_up_h2f) rso_fw_rx(&fw, bytes.data(), bytes.size());
  }
  SteadyTime now() const { return std::chrono::microseconds(fake.now_us); }
  // One 5 ms firmware period; the host ticks every 20 ms. Wheels are ideal: the encoders follow
  // the firmware's ramped setpoint while the drive is enabled (no plant dynamics here).
  void step(int n = 1) {
    for (int i = 0; i < n; ++i) {
      rso_fw_step(&fw);
      for (int w = 0; w < 2; ++w) {
        if (fake.motors_enabled)
          ticks[w] += fw.wheel[w].setpoint_rad_s * 0.005 / RSO_P_RAD_PER_TICK;
        fake.encoder_raw[w] = static_cast<std::uint16_t>(
            static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(ticks[w]))) & 0xFFFFu);
      }
      std::uint8_t buf[RSO_FAKE_TX_CAPACITY];
      const std::size_t len = rso_fake_hal_take_tx(&fake, buf, sizeof buf);
      if (link_up_f2h) client.on_bytes(std::span<const std::uint8_t>(buf, len), now());
      if (++k % 4 == 0) {
        client.tick(now());
        if (stream && client.status().state == LinkState::kConnected) {
          client.send_wheel_speeds(speeds, now());
        }
      }
      fake.now_us += 5000u;
    }
  }
  void step_ms(int ms) { step(ms / 5); }

  rso_fake_hal_t fake{};
  rso_hal_t hal{};
  rso_fw_t fw{};
  TransportClient client;
  bool link_up_h2f{true};
  bool link_up_f2h{true};
  bool stream{false};
  WheelSpeeds speeds{};
  int k{0};
  double ticks[2]{0.0, 0.0};
};

std::optional<ControlResult> wait_result(Loop& l, int max_ms = 500) {
  for (int t = 0; t < max_ms; t += 5) {
    if (auto r = l.client.take_result()) return r;
    l.step();
  }
  return std::nullopt;
}

}  // namespace

TEST(TransportClient, HandshakeEstablishesSessionAndVersion) {
  Loop l;
  l.client.connect(l.now());
  l.step_ms(50);
  ASSERT_EQ(l.client.status().state, LinkState::kConnected);
  EXPECT_EQ(l.client.status().session_id, l.fw.session_id);
  ASSERT_TRUE(l.client.status().firmware.has_value());
  EXPECT_EQ(l.client.status().firmware->proto_version, RSO_PROTO_VERSION);
  EXPECT_TRUE(l.client.status().telemetry_fresh);
  ASSERT_TRUE(l.client.status().telemetry.has_value());
  EXPECT_EQ(l.client.status().telemetry->state, RSO_FW_DISARMED);
}

TEST(TransportClient, ArmAndStreamDrivesTheFirmware) {
  Loop l;
  l.client.connect(l.now());
  l.step_ms(50);
  l.stream = true;  // zero commands while armed, like the real host loop
  ASSERT_TRUE(l.client.request(RSO_MSG_ARM, l.now()).has_value());
  auto r = wait_result(l);
  ASSERT_TRUE(r.has_value());
  EXPECT_EQ(r->result, RSO_ACK_OK);
  l.speeds = {3.0, 3.0};
  l.step_ms(500);
  EXPECT_EQ(l.fw.state, RSO_FW_ACTIVE);
  EXPECT_TRUE(l.fake.motors_enabled);
  EXPECT_NEAR(l.fw.cmd_rad_s[0], 3.0f, 1e-3f);
  EXPECT_EQ(l.fw.counters.rx_rejected, 0u) << "every frame the client sent was valid";
}

TEST(TransportClient, ArmWithoutClientStreamTripsFirmwareWatchdog) {
  Loop l;
  l.client.connect(l.now());
  l.step_ms(50);
  l.client.request(RSO_MSG_ARM, l.now());
  l.step_ms(400);  // no commands: firmware must stop by itself
  EXPECT_TRUE(l.fw.fault_flags & RSO_FAULT_BIT(RSO_FAULT_CMD_TIMEOUT));
}

TEST(TransportClient, TelemetryLossTriggersReconnectWithFirmwareDisarmed) {
  Loop l;
  l.client.connect(l.now());
  l.step_ms(50);
  l.stream = true;
  l.client.request(RSO_MSG_ARM, l.now());
  l.speeds = {2.0, 2.0};
  l.step_ms(300);
  ASSERT_EQ(l.fw.state, RSO_FW_ACTIVE);
  const auto old_session = l.client.status().session_id;
  l.link_up_f2h = false;  // firmware -> host direction dies
  l.step_ms(300);
  EXPECT_GE(l.client.status().counters.link_losses, 1u);
  EXPECT_NE(l.client.status().state, LinkState::kConnected);
  l.link_up_f2h = true;
  l.step_ms(1500);
  ASSERT_EQ(l.client.status().state, LinkState::kConnected);
  EXPECT_NE(l.client.status().session_id, old_session) << "fresh session after reconnect";
  EXPECT_EQ(l.fw.state, RSO_FW_DISARMED) << "reconnect never leaves the robot armed";
  EXPECT_FALSE(l.fake.motors_enabled);
}

TEST(TransportClient, HostToFirmwareLossIsCaughtByFirmwareWatchdog) {
  Loop l;
  l.client.connect(l.now());
  l.step_ms(50);
  l.stream = true;
  l.client.request(RSO_MSG_ARM, l.now());
  l.speeds = {4.0, 4.0};
  l.step_ms(300);
  l.link_up_h2f = false;  // commands no longer arrive
  l.step_ms(2000);
  EXPECT_TRUE(l.fw.fault_flags & RSO_FAULT_BIT(RSO_FAULT_CMD_TIMEOUT));
  EXPECT_FALSE(l.fake.motors_enabled);
}

TEST(TransportClient, LocalRefusalOfInvalidCommands) {
  Loop l;
  EXPECT_FALSE(l.client.send_wheel_speeds({1.0, 1.0}, l.now())) << "not connected";
  l.client.connect(l.now());
  l.step_ms(50);
  EXPECT_FALSE(l.client.send_wheel_speeds({std::nan(""), 1.0}, l.now()));
  EXPECT_FALSE(l.client.send_wheel_speeds({50.0, 1.0}, l.now())) << "above limit";
  EXPECT_EQ(l.client.status().counters.commands_refused_locally, 3u);
}

TEST(TransportClient, AckTimeoutIsReported) {
  Loop l;
  l.client.connect(l.now());
  l.step_ms(50);
  l.link_up_h2f = false;
  l.client.request(RSO_MSG_ARM, l.now());
  auto r = wait_result(l, 1000);
  ASSERT_TRUE(r.has_value());
  EXPECT_TRUE(r->timed_out);
}

TEST(TransportClient, EstopIsSentEvenWithoutSession) {
  Loop l;
  l.step();
  ASSERT_TRUE(l.client.request(RSO_MSG_ESTOP, l.now()).has_value());
  l.step();
  EXPECT_EQ(l.fw.state, RSO_FW_ESTOP);
  EXPECT_FALSE(l.client.request(RSO_MSG_ARM, l.now()).has_value()) << "arm needs a session";
}

TEST(TransportClient, FaultEventsAreForwarded) {
  Loop l;
  l.client.connect(l.now());
  l.step_ms(50);
  l.client.request(RSO_MSG_ESTOP, l.now());
  l.step_ms(20);
  const auto events = l.client.take_fault_events();
  ASSERT_FALSE(events.empty());
  EXPECT_EQ(events.front().fault_code, RSO_FAULT_ESTOP_MSG);
}

namespace {
// A firmware impostor that answers HELLO with a different protocol version.
struct WrongVersionFirmware : ByteSink {
  TransportClient* client{nullptr};
  rso_decoder_t d = [] {
    rso_decoder_t x;
    rso_decoder_init(&x);
    return x;
  }();
  void write(std::span<const std::uint8_t> bytes) override {
    for (auto b : bytes) {
      rso_packet_t p;
      if (rso_decoder_feed(&d, b, &p) == RSO_DEC_PACKET && p.type == RSO_MSG_HELLO) {
        rso_msg_hello_t h;
        rso_msg_hello_decode(&p, &h);
        rso_msg_hello_ack_t a{42, h.host_nonce, 2, 0, 1, 0, 250, 12000, 5000};
        rso_packet_t out;
        rso_msg_hello_ack_encode(&a, &out);
        out.seq = 1;
        std::uint8_t f[RSO_MAX_FRAME];
        const auto n = rso_frame_encode(&out, f, sizeof f);
        reply.assign(f, f + n);
      }
    }
  }
  std::vector<std::uint8_t> reply;
};
}  // namespace

TEST(TransportClient, ProtocolVersionMismatchStopsTheClient) {
  WrongVersionFirmware fw;
  TransportClient c(fw, TransportConfig{});
  c.connect(0ms);
  c.on_bytes(fw.reply, 1ms);
  EXPECT_EQ(c.status().state, LinkState::kVersionMismatch);
  EXPECT_FALSE(c.send_wheel_speeds({1.0, 1.0}, 2ms));
  c.tick(1s);
  EXPECT_EQ(c.status().state, LinkState::kVersionMismatch) << "terminal, no silent retry";
}

TEST(TransportClient, StaleHelloAckFromOldAttemptIsIgnored) {
  WrongVersionFirmware fw;
  TransportClient c(fw, TransportConfig{});
  c.connect(0ms);
  const auto first = fw.reply;
  c.tick(300ms);  // retry with a new nonce
  ASSERT_NE(fw.reply, first);
  c.on_bytes(first, 301ms);  // the late answer to the first attempt
  EXPECT_EQ(c.status().state, LinkState::kHandshaking);
  EXPECT_GE(c.status().counters.unexpected_packets, 1u);
}
