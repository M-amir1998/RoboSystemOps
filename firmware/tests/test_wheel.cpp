// Open-loop behaviour of the wheel channel (closed-loop tests with the plant are in sim/tests).
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "rso_fw/robot_params.h"
#include "rso_fw/wheel.h"

namespace {
rso_wheel_t make(int8_t enc = 1, int8_t mot = 1) {
  rso_wheel_config_t c;
  rso_wheel_default_config(&c, enc, mot);
  rso_wheel_t w;
  EXPECT_TRUE(rso_wheel_init(&w, &c));
  return w;
}
}  // namespace

TEST(Wheel, DefaultConfigIsValidAndUsesGeneratedParams) {
  rso_wheel_config_t c;
  rso_wheel_default_config(&c, 1, 1);
  EXPECT_TRUE(rso_wheel_config_valid(&c));
  EXPECT_EQ(c.max_speed_rad_s, RSO_P_MAX_WHEEL_RAD_S);
  EXPECT_EQ(c.pid.out_max, RSO_P_MAX_DUTY);
  EXPECT_GT(c.pid.kp, 0.0f);
  EXPECT_GT(c.pid.ki, 0.0f);
}

TEST(Wheel, InvalidConfigRejected) {
  rso_wheel_config_t c;
  rso_wheel_default_config(&c, 1, 1);
  c.motor_polarity = 0;
  rso_wheel_t w;
  EXPECT_FALSE(rso_wheel_init(&w, &c));
  EXPECT_EQ(rso_wheel_control(&w, 5.0f, true, 0.005f, 0u), 0.0f);
  rso_wheel_default_config(&c, 1, 1);
  c.pid.out_max = 1.5f;  // duty beyond physical range
  EXPECT_FALSE(rso_wheel_init(&w, &c));
}

TEST(Wheel, DisabledAlwaysOutputsZeroAndResetsRamp) {
  auto w = make();
  for (int i = 0; i < 50; ++i) {
    rso_wheel_control(&w, 10.0f, true, 0.005f, static_cast<uint32_t>(i) * 5000u);
  }
  ASSERT_GT(std::abs(w.duty), 0.0f);
  EXPECT_EQ(rso_wheel_control(&w, 10.0f, false, 0.005f, 300000u), 0.0f);
  EXPECT_EQ(w.setpoint_rad_s, 0.0f);
  EXPECT_EQ(w.pid.integrator, 0.0f);
  // Re-enabling starts from a zero setpoint (slew), never from the stale command.
  rso_wheel_control(&w, 10.0f, true, 0.005f, 305000u);
  EXPECT_NEAR(w.setpoint_rad_s, RSO_P_MAX_WHEEL_ACCEL_RAD_S2 * 0.005f, 1e-5f);
}

TEST(Wheel, TargetIsClampedToMaxSpeed) {
  auto w = make();
  rso_wheel_control(&w, 1000.0f, true, 0.005f, 0u);
  EXPECT_EQ(w.target_rad_s, RSO_P_MAX_WHEEL_RAD_S);
  rso_wheel_control(&w, -1000.0f, true, 0.005f, 5000u);
  EXPECT_EQ(w.target_rad_s, -RSO_P_MAX_WHEEL_RAD_S);
}

TEST(Wheel, NonFiniteTargetTreatedAsZero) {
  auto w = make();
  for (float bad :
       {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()}) {
    rso_wheel_control(&w, bad, true, 0.005f, 0u);
    EXPECT_EQ(w.target_rad_s, 0.0f);
  }
}

TEST(Wheel, MotorPolarityInvertsDuty) {
  auto fwd = make(1, 1);
  auto inv = make(1, -1);
  const float a = rso_wheel_control(&fwd, 5.0f, true, 0.005f, 0u);
  const float b = rso_wheel_control(&inv, 5.0f, true, 0.005f, 0u);
  EXPECT_GT(a, 0.0f);
  EXPECT_FLOAT_EQ(a, -b);
}

TEST(Wheel, ZeroSetpointHasNoDeadbandChatter) {
  auto w = make();
  EXPECT_EQ(rso_wheel_control(&w, 0.0f, true, 0.005f, 0u), 0.0f);
}

TEST(Wheel, StallRequiresSustainedCondition) {
  auto w = make();
  // Encoder never moves (sense() never called with motion) while the target is high.
  uint32_t t = 0u;
  for (int i = 0; i < 400; ++i, t += 5000u) {
    rso_wheel_sense(&w, 0u, t);
    rso_wheel_control(&w, 10.0f, true, 0.005f, t);
    if (w.stalled) {
      break;
    }
  }
  ASSERT_TRUE(w.stalled);
  // Duty crosses the stall threshold once the ramp is high enough; the latch must follow
  // after stall_time_us (300 ms) of continuous condition, not immediately.
  EXPECT_GE(rso_elapsed_us(t, w.stall_since_us), 300000u);
  rso_wheel_control(&w, 0.0f, false, 0.005f, t);
  EXPECT_TRUE(w.stalled) << "stall stays latched while disabled";
  rso_wheel_clear_faults(&w);
  EXPECT_FALSE(w.stalled);
}
