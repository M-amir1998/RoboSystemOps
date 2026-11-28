// Regression tests for findings of the adversarial review of the firmware safety core
// (2026-11-28). Each test names the defect it pins down.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "fw_harness.hpp"
#include "rso_fw/pid.h"
#include "rso_fw/vel_estimator.h"

using fwtest::Harness;
using fwtest::kPeriodUs;

// [1] The driver register retains its duty across a disable: re-enabling must never power the
// bridge with the pre-cut duty.
TEST(FirmwareReview, ReEnableAfterCutNeverAppliesStaleDuty) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(8000, 8000, 600);
  ASSERT_GT(h.fake.duty_register[0], 0.3f);
  h.estop();
  EXPECT_EQ(h.fake.duty_register[0], 0.0f) << "duty zeroed before disable";
  EXPECT_EQ(h.fake.duty_register[1], 0.0f);
  EXPECT_FALSE(h.fake.motors_enabled);
  ASSERT_EQ(h.clear(), RSO_ACK_OK);
  h.step(5);
  h.heartbeat();
  ASSERT_EQ(h.arm(), RSO_ACK_OK);
  const float pre_cut = 0.3f;
  h.step();  // first ACTIVE period, no command yet
  EXPECT_TRUE(h.fake.motors_enabled);
  // Whatever was latched at the enable rise must be THIS period's computed duty (here a small
  // braking term against the decaying speed estimate), never the pre-cut value.
  EXPECT_FLOAT_EQ(h.fake.last_enable_rise_duty[0], h.fw.wheel[0].duty);
  EXPECT_FLOAT_EQ(h.fake.duty_register[0], h.fw.wheel[0].duty);
  EXPECT_LT(std::abs(h.fake.duty_register[0]), pre_cut);
  EXPECT_LT(std::abs(h.fake.duty_register[1]), pre_cut);
}

TEST(FirmwareReview, InitCutsAnEnergizedDriver) {
  rso_fw_config_t c;
  rso_fw_default_config(&c);
  for (bool valid : {true, false}) {
    if (!valid) c.command_timeout_ms = 1;
    Harness h(1'000'000u, &c, /*pre_energize=*/true);
    EXPECT_FALSE(h.fake.motors_enabled) << "valid=" << valid;
    EXPECT_EQ(h.fake.duty_register[0], 0.0f);
    EXPECT_EQ(h.fake.duty_register[1], 0.0f);
  }
}

// [2] A frozen encoder during a controlled stop must not complete as a clean DISARM.
TEST(FirmwareReview, FrozenEncoderDuringDisarmDoesNotEndAsCleanStop) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(3000, 3000, 600);
  h.freeze_encoder = true;
  h.drive_ms(3000, 3000, 100);
  if (h.state() == RSO_FW_ACTIVE) h.disarm();
  h.advance_ms(2500);
  EXPECT_NE(h.state(), RSO_FW_DISARMED) << "must not report a clean stop";
  EXPECT_NE(h.fw.fault_flags, 0u);
  EXPECT_FALSE(h.fake.motors_enabled);
}

// [3] Bounded stop attempt: residual motion keeps STOPPING from settling -> STOP_TIMEOUT.
TEST(FirmwareReview, StopTimeoutCutsAndLatches) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(2000, 2000, 400);
  ASSERT_EQ(h.disarm(), RSO_ACK_OK);
  h.freeze_encoder = true;
  h.residual_rad_s[0] = h.residual_rad_s[1] = 1.0;  // wheel keeps turning (e.g. pushed)
  int steps = 0;
  while (h.state() == RSO_FW_STOPPING && steps < 1000) {
    h.step();
    ++steps;
  }
  EXPECT_EQ(h.state(), RSO_FW_FAULT_LATCHED);
  EXPECT_TRUE(h.has_fault(RSO_FAULT_STOP_TIMEOUT) || h.has_fault(RSO_FAULT_STALL_LEFT) ||
              h.has_fault(RSO_FAULT_TRACKING_LEFT));
  EXPECT_FALSE(h.fake.motors_enabled);
  EXPECT_LE(steps * 5, 1520) << "bounded by stop_timeout_us (1.5 s)";
}

// [4] A controlled stop keeps the drive enabled and ramps at the configured rate.
TEST(FirmwareReview, ControlledStopRampsWithDriveEnabled) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(6000, 6000, 600);
  ASSERT_EQ(h.disarm(), RSO_ACK_OK);
  ASSERT_EQ(h.state(), RSO_FW_STOPPING);
  int n = 0;
  float prev = h.fw.wheel[0].setpoint_rad_s;
  while (h.state() == RSO_FW_STOPPING && n < 400) {
    EXPECT_TRUE(h.fake.motors_enabled) << "controlled stop, not a coast";
    h.step();
    EXPECT_GE(h.fw.wheel[0].setpoint_rad_s, prev - RSO_P_MAX_WHEEL_ACCEL_RAD_S2 * 0.005f - 1e-4f);
    EXPECT_LE(h.fw.wheel[0].setpoint_rad_s, prev + 1e-6f);
    prev = h.fw.wheel[0].setpoint_rad_s;
    ++n;
  }
  EXPECT_EQ(h.state(), RSO_FW_DISARMED);
  EXPECT_GE(n * 5, 300) << "6 rad/s at 20 rad/s^2 takes >= 300 ms";
}

// [5] A stuck clock: the physical ESTOP is still polled, and the stall itself latches.
TEST(FirmwareReview, StuckClockStillHonoursEstopInputAndLatches) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(3000, 3000, 200);
  h.fake.estop = true;
  for (int i = 0; i < 2; ++i) rso_fw_step(&h.fw);  // clock not advanced
  EXPECT_EQ(h.state(), RSO_FW_ESTOP);
  EXPECT_FALSE(h.fake.motors_enabled);

  Harness g;
  g.connect_and_arm();
  g.drive_ms(3000, 3000, 200);
  for (int i = 0; i < 10; ++i) rso_fw_step(&g.fw);
  EXPECT_TRUE(g.has_fault(RSO_FAULT_CLOCK_STUCK));
  EXPECT_EQ(g.state(), RSO_FW_FAULT_LATCHED);
  EXPECT_FALSE(g.fake.motors_enabled);
}

// [6][14][25] Configuration bounds.
TEST(FirmwareReview, InvalidConfigurationsAreRejected) {
  struct Mut {
    const char* name;
    void (*apply)(rso_fw_config_t&);
  };
  const Mut muts[] = {
      {"max_wheel above compiled", [](rso_fw_config_t& c) { c.max_wheel_mrad_s = 12001; }},
      {"max_wheel zero", [](rso_fw_config_t& c) { c.max_wheel_mrad_s = 0; }},
      {"stop speed NaN", [](rso_fw_config_t& c) { c.stop_speed_rad_s = std::nanf(""); }},
      {"stop speed zero", [](rso_fw_config_t& c) { c.stop_speed_rad_s = 0.0f; }},
      {"overrun zero", [](rso_fw_config_t& c) { c.overrun_limit_us = 0; }},
      {"overrun above loop windows", [](rso_fw_config_t& c) { c.overrun_limit_us = 100000; }},
      {"heartbeat zero", [](rso_fw_config_t& c) { c.heartbeat_timeout_ms = 0; }},
      {"telemetry zero", [](rso_fw_config_t& c) { c.telemetry_period_ms = 0; }},
      {"diag zero", [](rso_fw_config_t& c) { c.diag_period_ms = 0; }},
      {"stop timeout zero", [](rso_fw_config_t& c) { c.stop_timeout_us = 0; }},
      {"stop timeout huge", [](rso_fw_config_t& c) { c.stop_timeout_us = 0xFFFFFFFFu; }},
      {"command timeout below min", [](rso_fw_config_t& c) { c.command_timeout_ms = 49; }},
  };
  for (const auto& m : muts) {
    rso_fw_config_t c;
    rso_fw_default_config(&c);
    ASSERT_TRUE(rso_fw_config_valid(&c));
    m.apply(c);
    EXPECT_FALSE(rso_fw_config_valid(&c)) << m.name;
    Harness h(1'000'000u, &c);
    EXPECT_FALSE(h.ok) << m.name;
    h.step();
    EXPECT_TRUE(h.has_fault(RSO_FAULT_CONFIG_INVALID)) << m.name;
  }
}

// [7] Battery monitoring fails closed.
TEST(FirmwareReview, UnreadableBatteryIsAFaultCause) {
  rso_fw_config_t c;
  rso_fw_default_config(&c);
  c.battery_min_mv = 10500;
  Harness h(1'000'000u, &c);
  h.fake.battery_present = false;  // read fails
  h.step();
  h.hello();
  EXPECT_TRUE(h.has_fault(RSO_FAULT_BATTERY_UNAVAILABLE));
  EXPECT_EQ(h.arm(), RSO_ACK_FAULT_ACTIVE);
  EXPECT_EQ(h.clear(), RSO_ACK_FAULT_ACTIVE);
  h.fake.battery_present = true;
  h.fake.battery_mv = 12000;
  EXPECT_EQ(h.clear(), RSO_ACK_OK);
  h.heartbeat();
  EXPECT_EQ(h.arm(), RSO_ACK_OK);
}

// [20] Low battery while DISARMED latches and blocks ARM.
TEST(FirmwareReview, LowBatteryWhileDisarmedBlocksArm) {
  rso_fw_config_t c;
  rso_fw_default_config(&c);
  c.battery_min_mv = 10500;
  Harness h(1'000'000u, &c);
  h.fake.battery_present = true;
  h.fake.battery_mv = 10000;
  h.step();
  h.hello();
  EXPECT_EQ(h.state(), RSO_FW_FAULT_LATCHED);
  EXPECT_TRUE(h.has_fault(RSO_FAULT_BATTERY_LOW));
  EXPECT_EQ(h.arm(), RSO_ACK_FAULT_ACTIVE);
  EXPECT_EQ(h.clear(), RSO_ACK_FAULT_ACTIVE);
}

// [8] Host freshness does not alias after 2^32 us of silence.
TEST(FirmwareReview, HeartbeatFreshnessDoesNotAliasAcrossFullClockPeriod) {
  Harness h;
  h.step();
  h.hello();
  h.advance_ms(600);
  h.fake.now_us += 4294967296u - 500000u;  // total silence = 2^32 us + 100 ms
  h.step();
  EXPECT_EQ(h.arm(), RSO_ACK_NO_HEARTBEAT);
}

// [9] Command age saturates and stays saturated.
TEST(FirmwareReview, CommandAgeSaturatesWithoutWrapping) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(1000, 1000, 100);
  ASSERT_EQ(h.disarm(), RSO_ACK_OK);
  h.advance_ms(66000);
  ASSERT_TRUE(h.last_telemetry().has_value());
  EXPECT_EQ(h.last_telemetry()->cmd_age_ms, 0xFFFE);
  h.fake.now_us += 4294967296u - 66000000u + 20000u;  // the u32 difference wraps to ~20 ms
  h.step(5);
  EXPECT_EQ(h.last_telemetry()->cmd_age_ms, 0xFFFE) << "aliasing back to ~20 ms";
}

// [10] fw_time_ms is a monotonic millisecond counter across the microsecond clock wrap.
TEST(FirmwareReview, FirmwareTimeMsIsContinuousAcrossMicrosecondWrap) {
  Harness h(0xFFFFFFFFu - 10000u);
  const std::size_t mark = h.rx.size();
  h.step(10);
  const auto t = h.telemetry_since(mark);
  ASSERT_GE(t.size(), 2u);
  for (std::size_t i = 1; i < t.size(); ++i) {
    EXPECT_LE(static_cast<uint32_t>(t[i].fw_time_ms - t[i - 1].fw_time_ms), 100u);
  }
}

// [11] PID: overflow from extreme-but-valid gains never produces NaN duty.
TEST(FirmwareReview, PidNeverOutputsNaN) {
  rso_pid_config_t c{0.1f, 0.0f, 1e37f, 1.0f, -0.95f, 0.95f, 0.5f, 0.05f};
  rso_pid_t p;
  ASSERT_TRUE(rso_pid_init(&p, &c));
  rso_pid_step(&p, 0, 0, 0, 0.005f);
  rso_pid_step(&p, 0, 10, 0, 0.005f);
  const float out = rso_pid_step(&p, 0, 10, 0, 0.005f);
  EXPECT_TRUE(std::isfinite(out));
  EXPECT_LE(std::abs(out), 0.95f);
}

// [13] Back-to-back samples do not corrupt the velocity estimate.
TEST(FirmwareReview, VelocityEstimateIgnoresBackToBackSamples) {
  rso_vel_est_t v;
  const float rpt = 6.2831853f / 3200.0f;
  ASSERT_TRUE(rso_vel_est_init(&v, 4u, rpt, 1.0f, 50000u));
  uint32_t t = 0;
  float est = 0;
  auto pos_at = [&](uint32_t us) {
    return static_cast<uint32_t>(std::floor(8.0 * us * 1e-6 / rpt));
  };
  for (int k = 0; k < 40; ++k, t += 5000) est = rso_vel_est_update(&v, pos_at(t), t);
  for (int k = 0; k < 5; ++k, t += 20) est = rso_vel_est_update(&v, pos_at(t), t);
  EXPECT_NEAR(est, 8.0f, 1.0f);
}

// [15] Lower-severity requests during a watchdog stop never downgrade the latch.
TEST(FirmwareReview, ReconnectOrDisarmDuringWatchdogStopKeepsTheLatch) {
  for (int variant = 0; variant < 2; ++variant) {
    Harness h;
    h.connect_and_arm();
    h.drive_ms(5000, 5000, 200);
    while (h.state() == RSO_FW_ACTIVE) h.step();
    ASSERT_EQ(h.state(), RSO_FW_STOPPING);
    if (variant == 0)
      h.hello(0x2222u);
    else
      EXPECT_EQ(h.disarm(), RSO_ACK_OK);
    h.advance_ms(1000);
    EXPECT_EQ(h.state(), RSO_FW_FAULT_LATCHED) << variant;
    EXPECT_TRUE(h.has_fault(RSO_FAULT_CMD_TIMEOUT));
    EXPECT_EQ(h.fw.last_stop_reason, RSO_STOP_CMD_TIMEOUT);
    h.heartbeat();
    EXPECT_EQ(h.arm(), RSO_ACK_FAULT_ACTIVE);
  }
}

// [17] Silence that spans the 32-bit clock wrap still trips the watchdog on time.
TEST(FirmwareReview, WatchdogTripsAcrossClockWrap) {
  Harness h(0xFFFFFFFFu - 300'000u);
  h.connect_and_arm();
  h.drive_ms(2000, 2000, 200);  // last command ~95 ms before the wrap
  int steps = 0;
  while (h.state() == RSO_FW_ACTIVE && steps < 100) {
    h.step();
    ++steps;
  }
  EXPECT_TRUE(h.has_fault(RSO_FAULT_CMD_TIMEOUT));
  EXPECT_GE(steps * 5, 220);
  EXPECT_LE(steps * 5, 260);
}

// [18] Immediate events during STOPPING still cut at once.
TEST(FirmwareReview, TimingOverrunDuringStoppingCutsImmediately) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(3000, 3000, 200);
  ASSERT_EQ(h.disarm(), RSO_ACK_OK);
  ASSERT_EQ(h.state(), RSO_FW_STOPPING);
  h.fake.now_us += 80'000u;
  h.step();
  EXPECT_TRUE(h.has_fault(RSO_FAULT_TIMING_OVERRUN));
  EXPECT_EQ(h.state(), RSO_FW_FAULT_LATCHED);
  EXPECT_FALSE(h.fake.motors_enabled);
}

// [19] Rejected commands never feed the watchdog.
TEST(FirmwareReview, RejectedCommandsDoNotFeedTheWatchdog) {
  Harness h;
  h.connect_and_arm();
  const int32_t bad = h.fw.cfg.max_wheel_mrad_s + 1;
  for (int i = 0; i < 15; ++i) {
    h.cmd(bad, 0);
    h.heartbeat();
    h.step(4);
  }
  EXPECT_TRUE(h.has_fault(RSO_FAULT_CMD_TIMEOUT));

  Harness g;
  g.connect_and_arm();
  g.cmd(1000, 1000, 150, 100);
  for (int i = 0; i < 15; ++i) {
    g.cmd(1000, 1000, 150, 100);  // duplicate sequence number
    g.step(4);
  }
  EXPECT_TRUE(g.has_fault(RSO_FAULT_CMD_TIMEOUT));
}

// [21] Each fault is reported once as an event and continuously in telemetry.
TEST(FirmwareReview, FaultReportedOnceAsEventAndContinuouslyInTelemetry) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(4000, 4000, 100);
  h.fake.estop = true;
  h.step(100);
  int events = 0;
  for (const auto& e : h.fault_events()) events += e.fault_code == RSO_FAULT_ESTOP_INPUT ? 1 : 0;
  EXPECT_EQ(events, 1);
  const auto t = h.last_telemetry();
  ASSERT_TRUE(t.has_value());
  EXPECT_EQ(t->state, RSO_FW_ESTOP);
  EXPECT_TRUE(t->fault_flags & RSO_FAULT_BIT(RSO_FAULT_ESTOP_INPUT));
  EXPECT_EQ(t->last_stop_reason, RSO_STOP_ESTOP);
}

// [22] ARM keeps the sequence baseline within a session (only HELLO resets it).
TEST(FirmwareReview, StaleCommandFromBeforeRearmIsRejected) {
  Harness h;
  h.connect_and_arm();
  h.cmd(1000, 1000, 150, 100);
  h.step();
  ASSERT_EQ(h.disarm(), RSO_ACK_OK);
  h.advance_ms(500);
  h.heartbeat();
  ASSERT_EQ(h.arm(), RSO_ACK_OK);
  const auto rej = h.fw.counters.rx_rejected;
  h.cmd(9000, 9000, 150, 50);  // older than the last accepted command
  EXPECT_EQ(h.fw.counters.rx_rejected, rej + 1);
  EXPECT_FALSE(h.fw.cmd_valid);
  h.cmd(2000, 2000, 150, 101);
  EXPECT_TRUE(h.fw.cmd_valid);
}

// [23] Right-wheel faults are attributed to the right wheel and recovery works.
TEST(FirmwareReview, RightWheelFaultAndRecovery) {
  Harness h;
  h.connect_and_arm();
  h.drive_ms(6000, 6000, 600);
  h.freeze[1] = true;
  for (int i = 0; i < 100 && h.state() == RSO_FW_ACTIVE; ++i) h.drive_ms(6000, 6000, 20);
  EXPECT_TRUE(h.has_fault(RSO_FAULT_STALL_RIGHT) || h.has_fault(RSO_FAULT_TRACKING_RIGHT));
  EXPECT_FALSE(h.has_fault(RSO_FAULT_STALL_LEFT) || h.has_fault(RSO_FAULT_TRACKING_LEFT));
  h.freeze[1] = false;
  EXPECT_EQ(h.clear(), RSO_ACK_OK);
  EXPECT_FALSE(h.fw.wheel[1].stalled);
  EXPECT_FALSE(h.fw.wheel[1].tracking_fault);
  h.heartbeat();
  ASSERT_EQ(h.arm(), RSO_ACK_OK);
  h.drive_ms(2000, 2000, 400);
  EXPECT_EQ(h.state(), RSO_FW_ACTIVE);
}

// [24] A lowered timeout takes effect and HELLO_ACK reports the active limits.
TEST(FirmwareReview, LoweredLimitsTakeEffectAndAreReported) {
  Harness h;
  h.step();
  h.hello();
  ASSERT_EQ(h.config_set(100, 6000), RSO_ACK_OK);
  h.hello(0x5151u);
  ASSERT_TRUE(h.last_hello_ack.has_value());
  EXPECT_EQ(h.last_hello_ack->command_timeout_ms, 100);
  EXPECT_EQ(h.last_hello_ack->max_wheel_mrad_s, 6000);
  h.heartbeat();
  ASSERT_EQ(h.arm(), RSO_ACK_OK);
  h.drive_ms(2000, 2000, 200);
  int steps = 0;
  while (h.state() == RSO_FW_ACTIVE && steps < 100) {
    h.step();
    ++steps;
  }
  EXPECT_GE(steps * 5, 80);
  EXPECT_LE(steps * 5, 110);
}

// [27] Hardware watchdog kicked once per control step; NULL optional HAL entries are safe.
TEST(FirmwareReview, HardwareWatchdogCadenceAndOptionalEntries) {
  Harness h;
  h.step(10);
  EXPECT_EQ(h.fake.hw_watchdog_kicks, 10u);
  h.heartbeat();
  EXPECT_EQ(h.fake.hw_watchdog_kicks, 10u) << "RX does not kick";
  rso_fw_step(&h.fw);  // a real step (step() advanced the clock afterwards): kick
  rso_fw_step(&h.fw);  // same instant: no control step, no kick
  EXPECT_EQ(h.fake.hw_watchdog_kicks, 11u);

  rso_fake_hal_t f;
  rso_hal_t hal;
  rso_fake_hal_init(&f, &hal);
  hal.estop_asserted = nullptr;
  hal.battery_mv = nullptr;
  hal.hw_watchdog_kick = nullptr;
  rso_fw_t fw;
  rso_fw_config_t c;
  rso_fw_default_config(&c);
  ASSERT_TRUE(rso_fw_init(&fw, &hal, &c));
  for (int i = 0; i < 40; ++i) {
    rso_fw_step(&fw);
    f.now_us += kPeriodUs;
  }
  EXPECT_EQ(fw.state, RSO_FW_DISARMED);
}

// [29] Telemetry and diagnostics rates; no drops under normal load.
TEST(FirmwareReview, TelemetryRateAndNoDropsUnderNormalLoad) {
  Harness h;
  const std::size_t mark = h.rx.size();
  h.step(200);  // 1 s
  EXPECT_NEAR(h.count_type(RSO_MSG_TELEMETRY, mark), 50, 1);
  EXPECT_LE(h.count_type(RSO_MSG_DIAG, mark), 2);
  EXPECT_EQ(h.fw.tx.dropped_frames, 0u);
}

// [30] HELLO with an unsupported version: refused, existing session untouched.
TEST(FirmwareReview, UnsupportedHelloVersionKeepsSession) {
  Harness h;
  h.step();
  const uint32_t s = h.hello();
  const std::size_t mark = h.rx.size();
  h.hello(0x9999u, 2);
  EXPECT_EQ(h.ack_for(RSO_MSG_HELLO, h.last_seq, mark), RSO_ACK_UNSUPPORTED);
  EXPECT_EQ(h.count_type(RSO_MSG_HELLO_ACK, mark), 0);
  EXPECT_EQ(h.fw.session_id, s);
  h.session = s;
  EXPECT_EQ(h.arm(), RSO_ACK_OK);
}
