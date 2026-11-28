#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

#include "rso_sim/wheel_motor.hpp"

using rso::sim::WheelMotor;
using rso::sim::WheelMotorParams;

TEST(WheelMotor, SteadyStateMapHasDeadbandAndSaturation) {
  WheelMotor m{WheelMotorParams{}};
  EXPECT_EQ(m.steady_state_speed(0.02), 0.0) << "inside deadband";
  EXPECT_NEAR(m.steady_state_speed(1.0), 13.6, 1e-12);
  EXPECT_NEAR(m.steady_state_speed(5.0), 13.6, 1e-12) << "duty clamped";
  EXPECT_NEAR(m.steady_state_speed(-1.0), -13.6, 1e-12);
  EXPECT_EQ(m.steady_state_speed(std::nan("")), 0.0);
}

TEST(WheelMotor, FirstOrderResponseMatchesAnalyticSolution) {
  WheelMotor m{WheelMotorParams{}};
  const double target = m.steady_state_speed(0.5);
  double t = 0.0;
  for (int i = 0; i < 80; ++i) {  // 80 ms = one time constant
    m.step(0.5, true, 0.001);
    t += 0.001;
  }
  EXPECT_NEAR(m.speed_rad_s(), target * (1.0 - std::exp(-t / 0.08)), 1e-9);
}

TEST(WheelMotor, DisabledDriverCoastsToZero) {
  WheelMotor m{WheelMotorParams{}};
  for (int i = 0; i < 1000; ++i) m.step(0.8, true, 0.001);
  for (int i = 0; i < 1000; ++i) m.step(0.8, false, 0.001);
  EXPECT_LT(std::abs(m.speed_rad_s()), 0.01);
}

TEST(WheelMotor, EncoderQuantizesAndWraps16Bit) {
  WheelMotorParams p;
  WheelMotor m{p};
  for (int i = 0; i < 5000; ++i) m.step(0.9, true, 0.001);  // several revolutions
  const double expected = std::floor(m.angle_rad() / (2.0 * std::numbers::pi) * 3200.0);
  EXPECT_EQ(m.encoder_count(), static_cast<std::int64_t>(expected));
  EXPECT_EQ(m.encoder_raw(), static_cast<std::uint16_t>(m.encoder_count() & 0xFFFF));
}

TEST(WheelMotor, SignsModelWiring) {
  WheelMotorParams p;
  p.motor_sign = -1;
  p.encoder_sign = -1;
  WheelMotor m{p};
  for (int i = 0; i < 500; ++i) m.step(0.5, true, 0.001);
  EXPECT_LT(m.speed_rad_s(), 0.0) << "inverted motor wiring turns backwards on +duty";
  EXPECT_GT(m.encoder_count(), 0) << "inverted encoder counts up when turning backwards";
}

TEST(WheelMotor, StallAndFreezeHooks) {
  WheelMotor m{WheelMotorParams{}};
  for (int i = 0; i < 500; ++i) m.step(0.5, true, 0.001);
  m.set_encoder_frozen(true);
  const auto frozen = m.encoder_count();
  for (int i = 0; i < 500; ++i) m.step(0.5, true, 0.001);
  EXPECT_EQ(m.encoder_count(), frozen);
  EXPECT_GT(m.speed_rad_s(), 1.0) << "freeze affects sensing only";
  m.set_stalled(true);
  m.step(0.5, true, 0.001);
  EXPECT_EQ(m.speed_rad_s(), 0.0);
}
