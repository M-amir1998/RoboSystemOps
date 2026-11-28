// Closed-loop SIL tests: the real firmware wheel channel (C core) against the plant.
// Firmware runs at 200 Hz; the plant integrates at 1 kHz between control steps.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <iostream>
#include <vector>

#include "rso_fw/robot_params.h"
#include "rso_fw/wheel.h"
#include "rso_sim/prng.hpp"
#include "rso_sim/step_metrics.hpp"
#include "rso_sim/wheel_motor.hpp"

namespace {

rso::sim::WheelMotorParams plant_params() {
  rso::sim::WheelMotorParams p;
  p.no_load_speed_rad_s = RSO_P_NO_LOAD_SPEED_RAD_S;
  p.time_constant_s = RSO_P_TIME_CONSTANT_S;
  p.deadband_duty = RSO_P_DEADBAND_DUTY;
  p.counts_per_rev = RSO_P_COUNTS_PER_WHEEL_REV;
  return p;
}

struct Loop {
  explicit Loop(rso::sim::WheelMotorParams pp = plant_params(), int8_t enc = 1, int8_t mot = 1)
      : motor(pp) {
    rso_wheel_config_t c;
    rso_wheel_default_config(&c, enc, mot);
    EXPECT_TRUE(rso_wheel_init(&wheel, &c));
  }
  void step(float target, bool enabled = true, rso::sim::Prng* rng = nullptr) {
    rso_wheel_sense(&wheel, motor.encoder_raw(), t_us);
    const float duty = rso_wheel_control(&wheel, target, enabled, 0.005f, t_us);
    for (int k = 0; k < 5; ++k) {
      motor.step(duty, enabled, 0.001, rng);
    }
    t_us += 5000u;
  }
  double t() const { return t_us * 1e-6; }

  rso_wheel_t wheel{};
  rso::sim::WheelMotor motor;
  uint32_t t_us{0};
};

struct Trace {
  std::vector<double> t, y, ref;
  std::vector<std::uint8_t> sat;
};

rso::sim::StepMetrics metrics(const Trace& tr, double target) {
  return rso::sim::compute_step_metrics(tr.t, tr.y, tr.ref, tr.sat, 0.0, target);
}

}  // namespace

TEST(WheelClosedLoop, StepResponseMeetsDesignTargets) {
  Loop loop;
  Trace tr;
  const float target = 8.0f;
  for (int i = 0; i < 300; ++i) {  // 1.5 s
    loop.step(target);
    tr.t.push_back(loop.t());
    tr.y.push_back(loop.motor.speed_rad_s());
    tr.ref.push_back(loop.wheel.setpoint_rad_s);
    tr.sat.push_back(loop.wheel.saturated ? 1u : 0u);
  }
  const auto m = metrics(tr, target);
  std::cout << "[step 0->8 rad/s] rise=" << m.rise_time_s << "s overshoot=" << m.overshoot_pct
            << "% settle=" << m.settling_time_s << "s sse=" << m.steady_state_error
            << " rmse_vs_ramp=" << m.rmse_vs_reference << " sat=" << m.saturation_fraction << "\n";
  // The setpoint ramps at 20 rad/s^2, so 0->8 rad/s takes 0.4 s by design.
  EXPECT_LT(m.overshoot_pct, 5.0);
  EXPECT_GT(m.settling_time_s, 0.0);
  EXPECT_LT(m.settling_time_s, 0.8);
  EXPECT_LT(std::abs(m.steady_state_error), 0.1);
  EXPECT_LT(m.rmse_vs_reference, 1.0);
  EXPECT_EQ(m.saturation_fraction, 0.0);
  EXPECT_FALSE(loop.wheel.stalled);
  EXPECT_FALSE(loop.wheel.tracking_fault);
}

TEST(WheelClosedLoop, ReverseStepIsSymmetric) {
  Loop fwd, rev;
  for (int i = 0; i < 300; ++i) {
    fwd.step(6.0f);
    rev.step(-6.0f);
  }
  EXPECT_NEAR(fwd.motor.speed_rad_s(), 6.0, 0.1);
  EXPECT_NEAR(rev.motor.speed_rad_s(), -6.0, 0.1);
}

TEST(WheelClosedLoop, SaturatingCommandIsClampedAndRecoversWithoutWindup) {
  Loop loop;
  for (int i = 0; i < 400; ++i) loop.step(30.0f);  // request far beyond the limit
  EXPECT_EQ(loop.wheel.target_rad_s, RSO_P_MAX_WHEEL_RAD_S);
  EXPECT_NEAR(loop.motor.speed_rad_s(), RSO_P_MAX_WHEEL_RAD_S, 0.2);
  // Command zero: deceleration is slew-limited (12 rad/s at 20 rad/s^2 = 0.6 s), and no wound-up
  // integrator delays it.
  int steps = 0;
  while (std::abs(loop.motor.speed_rad_s()) > 0.3 && steps < 400) {
    loop.step(0.0f);
    ++steps;
  }
  EXPECT_LT(steps * 0.005, 0.8);
}

TEST(WheelClosedLoop, TorqueLimitedSaturationDoesNotWindUp) {
  auto pp = plant_params();
  Loop loop(pp);
  loop.motor.set_load_factor(0.5);  // max achievable ~6.45 rad/s
  float max_integrator = 0.0f;
  for (int i = 0; i < 400; ++i) {
    loop.step(10.0f);
    max_integrator = std::max(max_integrator, std::abs(loop.wheel.pid.integrator));
  }
  EXPECT_TRUE(loop.wheel.saturated);
  EXPECT_LE(max_integrator, loop.wheel.cfg.pid.i_limit + 1e-6f);
  EXPECT_TRUE(loop.wheel.tracking_fault) << "persistent inability to follow is reported";
  // Drop to an achievable speed: must converge quickly (no integrator unwinding delay).
  int steps = 0;
  while (std::abs(loop.motor.speed_rad_s() - 3.0) > 0.3 && steps < 400) {
    loop.step(3.0f);
    ++steps;
  }
  std::cout << "[anti-windup] recovery to 3 rad/s within 0.3: " << steps * 5 << " ms\n";
  EXPECT_LT(steps * 0.005, 0.5);
}

TEST(WheelClosedLoop, DisableGivesZeroDutyImmediately) {
  Loop loop;
  for (int i = 0; i < 200; ++i) loop.step(8.0f);
  loop.step(8.0f, /*enabled=*/false);
  EXPECT_EQ(loop.wheel.duty, 0.0f);
}

TEST(WheelClosedLoop, MechanicalStallIsDetectedAfterHoldTime) {
  Loop loop;
  for (int i = 0; i < 200; ++i) loop.step(6.0f);
  ASSERT_FALSE(loop.wheel.stalled);
  loop.motor.set_stalled(true);
  const double t_fault = loop.t();
  while (!loop.wheel.stalled && loop.t() < t_fault + 2.0) loop.step(6.0f);
  ASSERT_TRUE(loop.wheel.stalled);
  const double latency = loop.t() - t_fault;
  std::cout << "[stall] detection latency " << latency * 1000 << " ms\n";
  EXPECT_GE(latency, 0.3) << "must persist for stall_time_us";
  EXPECT_LT(latency, 0.6);
}

TEST(WheelClosedLoop, EncoderFreezeIsDetected) {
  Loop loop;
  for (int i = 0; i < 200; ++i) loop.step(6.0f);
  loop.motor.set_encoder_frozen(true);
  const double t_fault = loop.t();
  while (!loop.wheel.stalled && loop.t() < t_fault + 2.0) loop.step(6.0f);
  ASSERT_TRUE(loop.wheel.stalled) << "frozen encoder: duty rises, measured speed ~0";
  std::cout << "[encoder freeze] detection latency " << (loop.t() - t_fault) * 1000 << " ms\n";
}

TEST(WheelClosedLoop, MatchingPolarityConfigTracksForward) {
  auto pp = plant_params();
  pp.motor_sign = -1;
  pp.encoder_sign = -1;
  Loop loop(pp, /*enc=*/-1, /*mot=*/-1);
  for (int i = 0; i < 300; ++i) loop.step(5.0f);
  EXPECT_NEAR(loop.motor.speed_rad_s(), 5.0, 0.1) << "physical forward rotation";
}

TEST(WheelClosedLoop, EncoderPolarityMismatchIsDetected) {
  auto pp = plant_params();
  pp.encoder_sign = -1;  // wiring reversed, firmware not configured for it
  Loop loop(pp);
  bool detected = false;
  for (int i = 0; i < 400 && !detected; ++i) {
    loop.step(5.0f);
    detected = loop.wheel.tracking_fault;
  }
  EXPECT_TRUE(detected) << "runaway with inverted feedback must latch a tracking fault";
}

TEST(WheelClosedLoop, DeterministicWithSeededNoise) {
  auto pp = plant_params();
  pp.speed_noise_rad_s = 0.05;
  Loop a(pp), b(pp);
  rso::sim::Prng ra(123), rb(123);
  for (int i = 0; i < 300; ++i) {
    a.step(7.0f, true, &ra);
    b.step(7.0f, true, &rb);
    ASSERT_EQ(a.motor.speed_rad_s(), b.motor.speed_rad_s()) << "step " << i;
    ASSERT_EQ(a.wheel.duty, b.wheel.duty);
  }
  EXPECT_NEAR(a.motor.speed_rad_s(), 7.0, 0.5);
}
