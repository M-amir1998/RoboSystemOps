// Safety state machine, session and watchdog tests for the firmware application core.
// Harness: firmware/tests/fw_harness.hpp (real firmware via wire protocol + fake HAL).
#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "fw_harness.hpp"

using fwtest::Harness;
using fwtest::kPeriodUs;

// ---- boot and configuration ----------------------------------------------------------------

TEST(Firmware, BootsDisarmedWithDriveDisabled) {
  Harness h;
  ASSERT_TRUE(h.ok);
  EXPECT_EQ(h.state(), RSO_FW_BOOT);
  EXPECT_FALSE(h.fake.motors_enabled);
  h.step();
  EXPECT_EQ(h.state(), RSO_FW_DISARMED);
  EXPECT_FALSE(h.fake.motors_enabled);
  auto t = h.last_telemetry();
  ASSERT_TRUE(t.has_value()) << "telemetry starts immediately";
  EXPECT_EQ(t->state, RSO_FW_DISARMED);
  EXPECT_EQ(t->cmd_age_ms, 0xFFFF) << "no command yet";
}

TEST(Firmware, InvalidConfigLatchesAndNeverDrives) {
  rso_fw_config_t c;
  rso_fw_default_config(&c);
  c.command_timeout_ms = 5000;  // above the compiled maximum
  Harness h(1'000'000u, &c);
  EXPECT_FALSE(h.ok);
  h.step();
  EXPECT_EQ(h.state(), RSO_FW_FAULT_LATCHED);
  EXPECT_TRUE(h.has_fault(RSO_FAULT_CONFIG_INVALID));
  h.hello();
  EXPECT_EQ(h.arm(), RSO_ACK_FAULT_ACTIVE);
  EXPECT_EQ(h.clear(), RSO_ACK_FAULT_ACTIVE) << "an invalid config cannot be cleared";
  EXPECT_FALSE(h.fake.motors_enabled);
}

TEST(Firmware, RefusesToRunWithIncompleteHal) {
  rso_fake_hal_t f;
  rso_hal_t hal;
  rso_fake_hal_init(&f, &hal);
  hal.motor_enable = nullptr;
  rso_fw_t fw;
  rso_fw_config_t c;
  rso_fw_default_config(&c);
  EXPECT_FALSE(rso_fw_init(&fw, &hal, &c));
  rso_fw_step(&fw);  // must be a harmless no-op
  EXPECT_EQ(fw.state, RSO_FW_BOOT);
}

// ---- session and arming --------------------------------------------------------------------

TEST(Firmware, ArmRequiresSessionHeartbeatAndDisarmedState) {
  Harness h;
  h.step();
  EXPECT_EQ(h.arm(0), RSO_ACK_BAD_SESSION) << "no session yet";
  const uint32_t s = h.hello();
  EXPECT_NE(s, 0u);
  EXPECT_EQ(h.arm(s + 1), RSO_ACK_BAD_SESSION) << "wrong session id";
  h.advance_ms(600);  // host silent longer than heartbeat_timeout (500 ms)
  EXPECT_EQ(h.arm(), RSO_ACK_NO_HEARTBEAT);
  h.heartbeat();
  EXPECT_EQ(h.arm(), RSO_ACK_OK);
  EXPECT_EQ(h.state(), RSO_FW_ACTIVE);
  EXPECT_EQ(h.arm(), RSO_ACK_BAD_STATE) << "already active";
}

TEST(Firmware, CommandsBeforeArmAreRejectedWithoutMotion) {
  Harness h;
  h.step();
  h.hello();
  const auto rejected = h.fw.counters.rx_rejected;
  h.cmd(5000, 5000);
  h.step(10);
  EXPECT_EQ(h.fw.counters.rx_rejected, rejected + 1);
  EXPECT_FALSE(h.fake.motors_enabled);
  EXPECT_EQ(h.fake.duty[0], 0.0f);
}

TEST(Firmware, ValidCommandDrivesBothWheels) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(4000, -2000, 400);
  EXPECT_TRUE(h.fake.motors_enabled);
  EXPECT_GT(h.fake.duty[0], 0.0f);
  EXPECT_LT(h.fake.duty[1], 0.0f);
  EXPECT_NEAR(h.fw.wheel[0].setpoint_rad_s, 4.0f, 1e-3f);
  auto t = h.last_telemetry();
  ASSERT_TRUE(t.has_value());
  EXPECT_EQ(t->state, RSO_FW_ACTIVE);
  EXPECT_GT(t->left_duty_permille, 0);
  EXPECT_LT(t->cmd_age_ms, 25);
}

// ---- command validation ---------------------------------------------------------------------

TEST(Firmware, DuplicateAndOldSequenceNumbersAreRejected) {
  Harness h;
  h.connect_and_arm();
  h.cmd(1000, 1000, 150, 100);
  h.step();
  const auto before = h.fw.counters.rx_rejected;
  h.cmd(9000, 9000, 150, 100);  // duplicate seq
  h.cmd(9000, 9000, 150, 99);   // older
  EXPECT_EQ(h.fw.counters.rx_rejected, before + 2);
  EXPECT_NEAR(h.fw.cmd_rad_s[0], 1.0f, 1e-6f) << "rejected frames never change the command";
}

TEST(Firmware, SequenceWrapAroundIsAccepted) {
  Harness h;
  h.connect_and_arm();
  h.cmd(1000, 1000, 150, 0xFFFF);
  h.cmd(2000, 2000, 150, 0x0000);
  EXPECT_NEAR(h.fw.cmd_rad_s[0], 2.0f, 1e-6f);
  EXPECT_EQ(h.fw.last_cmd_seq, 0u);
}

TEST(Firmware, OutOfRangeCommandIsRejectedNotClamped) {
  Harness h;
  h.connect_and_arm();
  h.cmd(1000, 1000);
  const int32_t too_fast = h.fw.cfg.max_wheel_mrad_s + 1;
  h.cmd(too_fast, 0);
  h.cmd(0, -too_fast);
  EXPECT_NEAR(h.fw.cmd_rad_s[0], 1.0f, 1e-6f);
  EXPECT_NEAR(h.fw.cmd_rad_s[1], 1.0f, 1e-6f);
}

TEST(Firmware, ZeroTtlRejectedAndTtlCappedAtFirmwareTimeout) {
  Harness h;
  h.connect_and_arm();
  const auto before = h.fw.counters.rx_rejected;
  h.cmd(1000, 1000, 0);
  EXPECT_EQ(h.fw.counters.rx_rejected, before + 1);
  h.cmd(1000, 1000, 60000);
  EXPECT_EQ(rso_elapsed_us(h.fw.cmd_expires_us, h.fw.cmd_received_us),
            uint32_t{h.fw.cfg.command_timeout_ms} * 1000u);
}

TEST(Firmware, ExpiredTtlHoldsZeroButStaysActive) {
  Harness h;
  h.connect_and_arm();
  h.cmd(3000, 3000, 60);
  h.step(4);  // 20 ms: still valid
  EXPECT_TRUE(h.fw.cmd_valid);
  h.heartbeat();
  h.step(10);  // 70 ms > TTL, < watchdog
  EXPECT_FALSE(h.fw.cmd_valid);
  EXPECT_EQ(h.state(), RSO_FW_ACTIVE);
  EXPECT_EQ(h.fw.wheel[0].target_rad_s, 0.0f) << "expired command no longer applied";
  EXPECT_EQ(h.fw.wheel[1].target_rad_s, 0.0f);
  const float s = h.fw.wheel[0].setpoint_rad_s;
  h.step(2);
  EXPECT_LT(h.fw.wheel[0].setpoint_rad_s, s) << "setpoint ramps towards zero";
}

TEST(Firmware, OtherSessionCommandsRejected) {
  Harness h;
  h.connect_and_arm();
  h.cmd(1000, 1000);
  h.cmd(9000, 9000, 150, std::nullopt, h.session ^ 0x5555u);
  EXPECT_NEAR(h.fw.cmd_rad_s[0], 1.0f, 1e-6f);
}

// ---- watchdog and host failure --------------------------------------------------------------

TEST(Firmware, HostSilenceTripsWatchdogStopsAndLatches) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(6000, 6000, 600);
  ASSERT_EQ(h.state(), RSO_FW_ACTIVE);
  // Host freezes: no more frames of any kind.
  int steps = 0;
  while (h.state() == RSO_FW_ACTIVE && steps < 200) {
    h.step();
    ++steps;
  }
  const double trip_ms = steps * kPeriodUs / 1000.0;
  EXPECT_GE(trip_ms, h.fw.cfg.command_timeout_ms - 25.0);
  EXPECT_LE(trip_ms, h.fw.cfg.command_timeout_ms + 10.0);
  EXPECT_EQ(h.state(), RSO_FW_STOPPING) << "controlled stop first";
  EXPECT_TRUE(h.has_fault(RSO_FAULT_CMD_TIMEOUT));
  h.advance_ms(1000);
  EXPECT_EQ(h.state(), RSO_FW_FAULT_LATCHED);
  EXPECT_FALSE(h.fake.motors_enabled);
  EXPECT_EQ(h.fw.last_stop_reason, RSO_STOP_CMD_TIMEOUT);
  ASSERT_FALSE(h.fault_events().empty());
  EXPECT_EQ(h.fault_events().front().fault_code, RSO_FAULT_CMD_TIMEOUT);
  EXPECT_EQ(h.fw.counters.watchdog_trips, 1u);
}

TEST(Firmware, ArmingWithoutCommandStreamTripsWatchdog) {
  Harness h;
  h.connect_and_arm();
  h.advance_ms(300);
  EXPECT_TRUE(h.has_fault(RSO_FAULT_CMD_TIMEOUT));
  EXPECT_NE(h.state(), RSO_FW_ACTIVE);
}

TEST(Firmware, LatchedFaultNeverResumesMotionByItself) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(5000, 5000, 200);
  h.advance_ms(1500);  // watchdog -> stop -> latched
  ASSERT_EQ(h.state(), RSO_FW_FAULT_LATCHED);
  // A host that comes back and simply resumes commanding must not move the robot.
  h.heartbeat();
  h.drive_ms(5000, 5000, 200);
  EXPECT_EQ(h.state(), RSO_FW_FAULT_LATCHED);
  EXPECT_FALSE(h.fake.motors_enabled);
  EXPECT_EQ(h.arm(), RSO_ACK_FAULT_ACTIVE);
  // Explicit operator path: clear (-> DISARMED, still no motion), then arm.
  EXPECT_EQ(h.clear(), RSO_ACK_OK);
  EXPECT_EQ(h.state(), RSO_FW_DISARMED);
  h.step(5);
  EXPECT_FALSE(h.fake.motors_enabled);
  EXPECT_EQ(h.arm(), RSO_ACK_OK);
  h.drive_ms(2000, 2000, 100);
  EXPECT_TRUE(h.fake.motors_enabled);
}

TEST(Firmware, TelemetryStartsImmediatelyEvenLateInClockRange) {
  for (uint32_t start : {0u, 0x7FFFFFFFu, 0x80000001u, 0xFFFFFF00u}) {
    Harness h(start);
    h.step(5);  // 25 ms
    int telemetry = 0;
    for (auto& p : h.rx) telemetry += (p.type == RSO_MSG_TELEMETRY) ? 1 : 0;
    EXPECT_GE(telemetry, 2) << "start=" << start;
  }
}

TEST(Firmware, WatchdogUsesMonotonicTimeAcrossClockWrap) {
  Harness h(0xFFFFFFFFu - 300'000u);  // wraps 300 ms into the test
  h.connect_and_arm();
  h.drive_ms(2000, 2000, 1000);  // streams normally across the wrap
  EXPECT_EQ(h.state(), RSO_FW_ACTIVE) << "no spurious timeout at the 32-bit wrap";
  EXPECT_FALSE(h.has_fault(RSO_FAULT_CMD_TIMEOUT));
}

// ---- reconnect --------------------------------------------------------------------------------

TEST(Firmware, ReconnectStopsDiscardsCommandsAndRequiresRearm) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(5000, 5000, 400);
  const uint32_t old_session = h.session;
  const uint32_t new_session = h.hello(0x1111u);  // host process restarted
  EXPECT_NE(new_session, old_session);
  EXPECT_FALSE(h.fw.cmd_valid) << "pending command discarded";
  EXPECT_EQ(h.state(), RSO_FW_STOPPING);
  h.advance_ms(1000);
  EXPECT_EQ(h.state(), RSO_FW_DISARMED);
  EXPECT_EQ(h.fw.last_stop_reason, RSO_STOP_RECONNECT);
  // Stale frames from the old session (e.g. buffered in the link) are ignored.
  h.cmd(9000, 9000, 150, std::nullopt, old_session);
  EXPECT_EQ(h.arm(old_session), RSO_ACK_BAD_SESSION);
  EXPECT_FALSE(h.fake.motors_enabled);
  EXPECT_FALSE(h.has_fault(RSO_FAULT_CMD_TIMEOUT)) << "reconnect is not a fault";
  EXPECT_EQ(h.arm(), RSO_ACK_NO_HEARTBEAT) << "1 s of silence: host liveness is stale";
  h.heartbeat();
  EXPECT_EQ(h.arm(), RSO_ACK_OK);
}

TEST(Firmware, DisarmIsHonouredFromAnySession) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(3000, 3000, 200);
  EXPECT_EQ(h.disarm(h.session ^ 0xFFFFu), RSO_ACK_OK);
  EXPECT_EQ(h.state(), RSO_FW_STOPPING);
  h.advance_ms(1000);
  EXPECT_EQ(h.state(), RSO_FW_DISARMED);
  EXPECT_EQ(h.fw.fault_flags, 0u) << "a requested disarm is not a fault";
}

// ---- emergency stop -------------------------------------------------------------------------

TEST(Firmware, SoftwareEstopCutsDriveImmediately) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(8000, 8000, 300);
  ASSERT_TRUE(h.fake.motors_enabled);
  h.estop();
  EXPECT_FALSE(h.fake.motors_enabled) << "cut inside the RX handler, before the next step";
  EXPECT_EQ(h.state(), RSO_FW_ESTOP);
  h.drive_ms(8000, 8000, 100);
  EXPECT_FALSE(h.fake.motors_enabled);
  EXPECT_EQ(h.clear(), RSO_ACK_OK);
  EXPECT_EQ(h.state(), RSO_FW_DISARMED);
}

TEST(Firmware, PhysicalEstopInputBlocksClearUntilReleased) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(4000, 4000, 200);
  h.fake.estop = true;
  h.step();
  EXPECT_EQ(h.state(), RSO_FW_ESTOP);
  EXPECT_FALSE(h.fake.motors_enabled);
  EXPECT_EQ(h.clear(), RSO_ACK_FAULT_ACTIVE) << "cause still present";
  h.fake.estop = false;
  EXPECT_EQ(h.clear(), RSO_ACK_OK);
  EXPECT_EQ(h.state(), RSO_FW_DISARMED);
}

TEST(Firmware, EstopIsNeverDowngradedByLaterEvents) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(4000, 4000, 100);
  h.estop();
  h.hello();
  h.disarm();
  h.advance_ms(500);
  EXPECT_EQ(h.state(), RSO_FW_ESTOP);
}

// ---- wheel faults and timing ------------------------------------------------------------------

TEST(Firmware, EncoderFreezeWhileDrivingLatchesStallAndCutsDrive) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(6000, 6000, 600);
  h.freeze_encoder = true;
  for (int i = 0; i < 100 && h.state() == RSO_FW_ACTIVE; ++i) h.drive_ms(6000, 6000, 20);
  EXPECT_EQ(h.state(), RSO_FW_FAULT_LATCHED);
  EXPECT_TRUE(h.has_fault(RSO_FAULT_STALL_LEFT) || h.has_fault(RSO_FAULT_TRACKING_LEFT));
  EXPECT_FALSE(h.fake.motors_enabled) << "immediate cut, no ramp through a broken loop";
  EXPECT_EQ(h.fw.last_stop_reason, RSO_STOP_FAULT);
}

TEST(Firmware, SchedulerStallWhileDrivingLatchesTimingFault) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(3000, 3000, 200);
  h.fake.now_us += 80'000u;  // control loop did not run for 80 ms
  h.cmd(3000, 3000);
  h.step();
  EXPECT_TRUE(h.has_fault(RSO_FAULT_TIMING_OVERRUN));
  EXPECT_EQ(h.state(), RSO_FW_FAULT_LATCHED);
  EXPECT_FALSE(h.fake.motors_enabled);
}

TEST(Firmware, LowBatteryStopsAndLatches) {
  rso_fw_config_t c;
  rso_fw_default_config(&c);
  c.battery_min_mv = 10500;
  Harness h(1'000'000u, &c);
  h.fake.battery_present = true;
  h.fake.battery_mv = 12000;
  h.connect_and_arm();
  h.drive_ms(3000, 3000, 200);
  h.fake.battery_mv = 10000;
  h.cmd(3000, 3000);
  h.step();
  EXPECT_TRUE(h.has_fault(RSO_FAULT_BATTERY_LOW));
  h.advance_ms(1000);
  EXPECT_EQ(h.state(), RSO_FW_FAULT_LATCHED);
  EXPECT_EQ(h.clear(), RSO_ACK_FAULT_ACTIVE);
  h.fake.battery_mv = 12100;
  EXPECT_EQ(h.clear(), RSO_ACK_OK);
}

// ---- configuration --------------------------------------------------------------------------

TEST(Firmware, ConfigCanOnlyLowerLimitsWhileDisarmed) {
  Harness h;
  h.step();
  h.hello();
  EXPECT_EQ(h.config_set(200, 6000), RSO_ACK_OK);
  EXPECT_EQ(h.fw.cfg.max_wheel_mrad_s, 6000);
  EXPECT_EQ(h.config_set(400, 6000), RSO_ACK_OUT_OF_RANGE) << "timeout above compiled max";
  EXPECT_EQ(h.config_set(200, 50000), RSO_ACK_OUT_OF_RANGE) << "speed above compiled max";
  EXPECT_EQ(h.config_set(10, 6000), RSO_ACK_OUT_OF_RANGE) << "timeout below minimum";
  ASSERT_EQ(h.arm(), RSO_ACK_OK);
  EXPECT_EQ(h.config_set(200, 5000), RSO_ACK_BAD_STATE);
  h.cmd(7000, 7000);  // above the lowered limit
  EXPECT_FALSE(h.fw.cmd_valid);
}

// ---- robustness ------------------------------------------------------------------------------

TEST(Firmware, CorruptAndOversizedFramesNeverChangeActuation) {
  Harness h;
  h.connect_and_arm();
  h.cmd(2000, 2000);
  rso_msg_wheel_cmd_t m{h.session, 9000, 9000, 150};
  rso_packet_t p;
  rso_msg_wheel_cmd_encode(&m, &p);
  p.seq = 500;
  uint8_t frame[RSO_MAX_FRAME];
  const size_t n = rso_frame_encode(&p, frame, sizeof frame);
  std::vector<uint8_t> bad(frame, frame + n);
  bad[6] ^= 0x10u;  // corrupt payload: CRC must fail
  h.send_raw(bad);
  h.send_raw(std::vector<uint8_t>(300, 0x41));  // oversized run
  h.send_raw({0x00});
  EXPECT_NEAR(h.fw.cmd_rad_s[0], 2.0f, 1e-6f);
  EXPECT_EQ(h.fw.rx.stats.crc_errors, 1u);
  EXPECT_EQ(h.fw.rx.stats.oversize, 1u);
  h.cmd(3000, 3000);  // the link recovers for the next valid frame
  EXPECT_NEAR(h.fw.cmd_rad_s[0], 3.0f, 1e-6f);
}

TEST(Firmware, UnknownAndHostboundTypesAreCountedAndIgnored) {
  Harness h;
  h.step();
  h.hello();
  rso_packet_t p{};
  p.version = RSO_PROTO_VERSION;
  p.type = 0x7E;
  p.len = 3;
  h.send(p);
  rso_msg_telemetry_t t{};
  rso_msg_telemetry_encode(&t, &p);  // a firmware->host message echoed back
  h.send(p);
  EXPECT_EQ(h.fw.counters.rx_unknown_type, 2u);
  EXPECT_EQ(h.state(), RSO_FW_DISARMED);
}

TEST(Firmware, CommandFloodIsBoundedLastValidWins) {
  Harness h;
  h.connect_and_arm();
  for (int i = 0; i < 2000; ++i) h.cmd(i % 3000, i % 3000);
  EXPECT_NEAR(h.fw.cmd_rad_s[0], (1999 % 3000) * 0.001f, 1e-6f);
  h.step();
  EXPECT_LE(h.fw.tx.len, RSO_TXQ_CAPACITY);
  EXPECT_EQ(h.state(), RSO_FW_ACTIVE);
}

TEST(Firmware, FullTxFifoDropsWholeFramesOnly) {
  Harness h;
  h.connect_and_arm();
  h.fake.tx_limit_per_call = 3;  // nearly-full UART: 3 bytes per period
  h.drive_ms(1000, 1000, 2000);
  EXPECT_GT(h.fw.tx.dropped_frames, 0u) << "queue overflow is counted";
  h.fake.tx_limit_per_call = 0;
  h.step(40);
  // Everything that did reach the wire decodes cleanly: no partial frames were emitted.
  EXPECT_EQ(h.host_rx.stats.crc_errors + h.host_rx.stats.cobs_errors + h.host_rx.stats.short_frames,
            0u);
}

TEST(Firmware, DiagReportsReceiveErrors) {
  Harness h;
  h.step();
  h.send_raw({0x05, 0x11, 0x00});  // COBS overrun
  h.advance_ms(1100);              // next DIAG
  bool found = false;
  for (auto& p : h.rx) {
    rso_msg_diag_t d;
    if (rso_msg_diag_decode(&p, &d) && d.rx_framing_errors >= 1u) found = true;
  }
  EXPECT_TRUE(found);
}
