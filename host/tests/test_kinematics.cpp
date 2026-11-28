#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>

#include "rso_host/kinematics.hpp"

using namespace rso::host;

namespace {
const DiffDriveGeometry kG{0.075, 0.36};
constexpr double kRadPerTick = 2.0 * std::numbers::pi / 3200.0;
}  // namespace

TEST(Kinematics, InverseMatchesHandComputedValues) {
  const auto s = inverse_kinematics(kG, {0.5, 1.0});
  EXPECT_NEAR(s.left_rad_s, (0.5 - 0.18) / 0.075, 1e-12);
  EXPECT_NEAR(s.right_rad_s, (0.5 + 0.18) / 0.075, 1e-12);
}

TEST(Kinematics, ForwardInverseRoundTrip) {
  for (double v : {-0.8, -0.1, 0.0, 0.3, 0.8}) {
    for (double w : {-1.5, -0.2, 0.0, 0.7, 1.5}) {
      const auto t = forward_kinematics(kG, inverse_kinematics(kG, {v, w}));
      EXPECT_NEAR(t.v, v, 1e-12);
      EXPECT_NEAR(t.w, w, 1e-12);
    }
  }
}

TEST(Kinematics, WheelLimitPreservesCurvature) {
  const WheelSpeeds s{6.0, 18.0};
  const auto l = limit_wheel_speeds(s, 12.0);
  EXPECT_DOUBLE_EQ(l.right_rad_s, 12.0);
  EXPECT_DOUBLE_EQ(l.left_rad_s, 4.0);
  const auto t0 = forward_kinematics(kG, s);
  const auto t1 = forward_kinematics(kG, l);
  EXPECT_NEAR(t0.w / t0.v, t1.w / t1.v, 1e-12) << "same path curvature";
  const auto nan = limit_wheel_speeds({std::nan(""), 1.0}, 12.0);
  EXPECT_EQ(nan.left_rad_s, 0.0);
  EXPECT_EQ(nan.right_rad_s, 0.0);
}

namespace {
// Ideal encoders for constant wheel speeds; returns odometry after `seconds`.
WheelOdometry run(double wl, double wr, double seconds, std::int64_t start_ticks = 0) {
  WheelOdometry odo(kG, kRadPerTick, 100000);
  const int steps = static_cast<int>(seconds * 50);
  for (int k = 0; k <= steps; ++k) {
    const double t = k / 50.0;
    const auto l = static_cast<std::int64_t>(std::floor(wl * t / kRadPerTick)) + start_ticks;
    const auto r = static_cast<std::int64_t>(std::floor(wr * t / kRadPerTick)) + start_ticks;
    odo.update(static_cast<std::int32_t>(static_cast<std::uint32_t>(l)),
               static_cast<std::int32_t>(static_cast<std::uint32_t>(r)),
               std::chrono::milliseconds(20 * k));
  }
  return odo;
}
}  // namespace

TEST(WheelOdometry, StraightLine) {
  const auto o = run(8.0, 8.0, 2.0);
  EXPECT_NEAR(o.pose().x, 8.0 * 0.075 * 2.0, 2e-3);
  EXPECT_NEAR(o.pose().y, 0.0, 1e-9);
  EXPECT_NEAR(o.pose().yaw, 0.0, 1e-9);
  EXPECT_NEAR(o.twist().v, 0.6, 0.02);
}

TEST(WheelOdometry, CircleMatchesAnalyticSolution) {
  const double wl = 4.0, wr = 8.0;
  const auto t = forward_kinematics(kG, {wl, wr});
  const double T = 2.0 * std::numbers::pi / t.w;  // about one revolution
  const auto o = run(wl, wr, T);
  // Compare with the analytic arc at the time of the last 50 Hz sample (not exactly T).
  const double t_end = std::floor(T * 50.0) / 50.0;
  const double R = t.v / t.w;
  const double th = t.w * t_end;
  EXPECT_NEAR(o.pose().x, R * std::sin(th), 2e-3);
  EXPECT_NEAR(o.pose().y, R * (1.0 - std::cos(th)), 2e-3);
  EXPECT_NEAR(o.pose().yaw, wrap_angle(th), 5e-3);
  EXPECT_NEAR(o.distance_m(), t.v * t_end, 2e-3);
}

TEST(WheelOdometry, SurvivesInt32TickWrap) {
  const auto a = run(10.0, 10.0, 1.0, 0x7FFFFF00LL);  // crosses INT32_MAX
  const auto b = run(10.0, 10.0, 1.0, 0);
  EXPECT_NEAR(a.pose().x, b.pose().x, 1e-9);
  EXPECT_EQ(a.rejected(), 0u);
}

TEST(WheelOdometry, RejectsImplausibleJumpAndKeepsPose) {
  WheelOdometry o(kG, kRadPerTick, 1000);
  o.update(0, 0, 0ms);
  o.update(100, 100, 20ms);
  const double x = o.pose().x;
  EXPECT_EQ(o.update(5'000'000, 100, 40ms), WheelOdometry::Result::kRejectedJump);
  EXPECT_EQ(o.pose().x, x);
  EXPECT_EQ(o.update(5'000'100, 200, 60ms), WheelOdometry::Result::kOk) << "re-baselined";
}

TEST(WheelOdometry, RejectsOutOfOrderSamples) {
  WheelOdometry o(kG, kRadPerTick, 1000);
  o.update(0, 0, 100ms);
  EXPECT_EQ(o.update(10, 10, 100ms), WheelOdometry::Result::kRejectedTime);
  EXPECT_EQ(o.update(10, 10, 90ms), WheelOdometry::Result::kRejectedTime);
  EXPECT_EQ(o.rejected(), 2u);
}

TEST(Angles, WrapAngle) {
  EXPECT_NEAR(wrap_angle(3.0 * std::numbers::pi), std::numbers::pi, 1e-12);
  EXPECT_NEAR(wrap_angle(-3.0 * std::numbers::pi), std::numbers::pi, 1e-12);
  EXPECT_NEAR(wrap_angle(0.1), 0.1, 1e-15);
}
