#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "rso_fw/pid.h"

namespace {
rso_pid_config_t cfg(float kp, float ki, float kd = 0.0f) {
  rso_pid_config_t c{};
  c.kp = kp;
  c.ki = ki;
  c.kd = kd;
  c.d_lpf_alpha = 1.0f;
  c.out_min = -1.0f;
  c.out_max = 1.0f;
  c.i_limit = 0.8f;
  c.max_dt_s = 0.1f;
  return c;
}
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();
}  // namespace

TEST(Pid, RejectsInvalidConfigAndThenOutputsZero) {
  rso_pid_t p;
  auto c = cfg(1.0f, 1.0f);
  c.out_min = 1.0f;  // empty output range
  EXPECT_FALSE(rso_pid_init(&p, &c));
  EXPECT_EQ(rso_pid_step(&p, 5.0f, 0.0f, 0.0f, 0.01f), 0.0f);
  c = cfg(-1.0f, 0.0f);
  EXPECT_FALSE(rso_pid_init(&p, &c)) << "negative gains are rejected";
  c = cfg(kNaN, 0.0f);
  EXPECT_FALSE(rso_pid_init(&p, &c));
}

TEST(Pid, ProportionalAndFeedforward) {
  rso_pid_t p;
  auto c = cfg(0.1f, 0.0f);
  ASSERT_TRUE(rso_pid_init(&p, &c));
  EXPECT_NEAR(rso_pid_step(&p, 5.0f, 3.0f, 0.25f, 0.005f), 0.25f + 0.2f, 1e-6f);
}

TEST(Pid, IntegratorAccumulatesInOutputUnits) {
  rso_pid_t p;
  auto c = cfg(0.0f, 2.0f);
  ASSERT_TRUE(rso_pid_init(&p, &c));
  for (int i = 0; i < 10; ++i) {
    rso_pid_step(&p, 1.0f, 0.0f, 0.0f, 0.01f);  // error 1 for 0.1 s
  }
  EXPECT_NEAR(p.integrator, 2.0f * 1.0f * 0.1f, 1e-5f);
}

TEST(Pid, OutputIsClampedAndSaturationReported) {
  rso_pid_t p;
  auto c = cfg(10.0f, 0.0f);
  ASSERT_TRUE(rso_pid_init(&p, &c));
  EXPECT_EQ(rso_pid_step(&p, 1.0f, 0.0f, 0.0f, 0.01f), 1.0f);
  EXPECT_TRUE(p.saturated);
  EXPECT_EQ(rso_pid_step(&p, -1.0f, 0.0f, 0.0f, 0.01f), -1.0f);
  EXPECT_TRUE(p.saturated);
  EXPECT_NEAR(rso_pid_step(&p, 0.01f, 0.0f, 0.0f, 0.01f), 0.1f, 1e-6f);
  EXPECT_FALSE(p.saturated);
}

TEST(Pid, AntiWindupStopsIntegrationWhileSaturated) {
  rso_pid_t p;
  auto c = cfg(0.5f, 5.0f);
  ASSERT_TRUE(rso_pid_init(&p, &c));
  // Large persistent error drives the output into saturation for 2 s.
  for (int i = 0; i < 200; ++i) {
    rso_pid_step(&p, 10.0f, 0.0f, 0.0f, 0.01f);
  }
  EXPECT_TRUE(p.saturated);
  // kp*e alone (5.0) saturates, so the integrator must not have grown at all.
  EXPECT_LT(std::abs(p.integrator), 1e-6f);
  // When the error reverses, the output responds immediately instead of unwinding.
  EXPECT_LT(rso_pid_step(&p, 0.0f, 1.0f, 0.0f, 0.01f), 0.0f);
}

TEST(Pid, AntiWindupStillIntegratesTowardsUnsaturation) {
  rso_pid_t p;
  auto c = cfg(0.0f, 1.0f);
  ASSERT_TRUE(rso_pid_init(&p, &c));
  p.integrator = 0.8f;
  // Feedforward 0.5 + integrator 0.8 = 1.3 > 1 (saturated high); a negative error must
  // still unwind the integrator.
  rso_pid_step(&p, 0.0f, 1.0f, 0.5f, 0.1f);
  EXPECT_NEAR(p.integrator, 0.7f, 1e-6f);
}

TEST(Pid, IntegratorClamp) {
  rso_pid_t p;
  auto c = cfg(0.0f, 100.0f);
  c.out_min = -10.0f;
  c.out_max = 10.0f;
  c.i_limit = 0.3f;
  ASSERT_TRUE(rso_pid_init(&p, &c));
  for (int i = 0; i < 100; ++i) {
    rso_pid_step(&p, 1.0f, 0.0f, 0.0f, 0.01f);
  }
  EXPECT_NEAR(p.integrator, 0.3f, 1e-6f);
}

TEST(Pid, DerivativeOnMeasurementHasNoSetpointKick) {
  rso_pid_t p;
  auto c = cfg(0.0f, 0.0f, 0.001f);
  ASSERT_TRUE(rso_pid_init(&p, &c));
  rso_pid_step(&p, 0.0f, 0.0f, 0.0f, 0.01f);
  EXPECT_EQ(rso_pid_step(&p, 100.0f, 0.0f, 0.0f, 0.01f), 0.0f) << "setpoint step: no kick";
  // Measurement moves by 1 in 10 ms: D term = -kd * 1 / 0.01 = -0.1 (inside the output range).
  EXPECT_NEAR(rso_pid_step(&p, 100.0f, 1.0f, 0.0f, 0.01f), -0.1f, 1e-5f);
}

TEST(Pid, NonFiniteInputsResetAndOutputZero) {
  rso_pid_t p;
  auto c = cfg(0.1f, 1.0f);
  ASSERT_TRUE(rso_pid_init(&p, &c));
  rso_pid_step(&p, 1.0f, 0.0f, 0.0f, 0.01f);
  for (float bad : {kNaN, kInf, -kInf}) {
    EXPECT_EQ(rso_pid_step(&p, bad, 0.0f, 0.0f, 0.01f), 0.0f);
    EXPECT_EQ(rso_pid_step(&p, 1.0f, bad, 0.0f, 0.01f), 0.0f);
    EXPECT_EQ(rso_pid_step(&p, 1.0f, 0.0f, bad, 0.01f), 0.0f);
    EXPECT_EQ(p.integrator, 0.0f);
  }
  EXPECT_EQ(p.invalid_inputs, 9u);
}

TEST(Pid, InvalidDtRejected) {
  rso_pid_t p;
  auto c = cfg(0.1f, 1.0f);
  ASSERT_TRUE(rso_pid_init(&p, &c));
  EXPECT_EQ(rso_pid_step(&p, 1.0f, 0.0f, 0.0f, 0.0f), 0.0f);
  EXPECT_EQ(rso_pid_step(&p, 1.0f, 0.0f, 0.0f, -0.01f), 0.0f);
  EXPECT_EQ(rso_pid_step(&p, 1.0f, 0.0f, 0.0f, 0.5f), 0.0f) << "dt above max_dt (stall)";
  EXPECT_EQ(rso_pid_step(&p, 1.0f, 0.0f, 0.0f, kNaN), 0.0f);
}

TEST(Pid, ResetClearsState) {
  rso_pid_t p;
  auto c = cfg(0.1f, 1.0f);
  ASSERT_TRUE(rso_pid_init(&p, &c));
  rso_pid_step(&p, 1.0f, 0.0f, 0.0f, 0.01f);
  rso_pid_reset(&p);
  EXPECT_EQ(p.integrator, 0.0f);
  EXPECT_EQ(p.output, 0.0f);
  EXPECT_FALSE(p.has_prev);
}
