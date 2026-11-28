#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "rso_host/arbiter.hpp"

using namespace rso::host;

namespace {
Inhibits active() { return Inhibits{false, false, true, 1.0}; }

// Run the arbiter at 50 Hz for `ms`, re-submitting the command every cycle.
ArbiterOutput drive(CommandArbiter& a, CommandSource s, Twist2D cmd, SteadyTime& t, int ms,
                    Inhibits inh = active()) {
  ArbiterOutput out;
  for (int i = 0; i < ms / 20; ++i) {
    a.submit(s, cmd, t);
    out = a.update(t, inh);
    t += 20ms;
  }
  return out;
}
}  // namespace

TEST(Arbiter, MissionCommandPassesAfterAccelerationRamp) {
  CommandArbiter a{ArbiterConfig{}};
  SteadyTime t{};
  const auto out = drive(a, CommandSource::kMission, {0.5, 0.0}, t, 2000);
  EXPECT_EQ(out.selected, CommandSource::kMission);
  EXPECT_NEAR(out.twist.v, 0.5, 1e-9);
  EXPECT_EQ(out.inhibit, InhibitReason::kNone);
}

TEST(Arbiter, AccelerationIsLimited) {
  CommandArbiter a{ArbiterConfig{}};
  SteadyTime t{};
  a.update(t, active());
  t += 20ms;
  a.submit(CommandSource::kMission, {0.8, 0.0}, t);
  const auto out = a.update(t, active());
  EXPECT_NEAR(out.twist.v, 0.8 * 0.02, 1e-9) << "0.8 m/s^2 * 20 ms";
  EXPECT_TRUE(out.limited);
}

TEST(Arbiter, TeleopOverridesOnlyWhenAuthorized) {
  CommandArbiter a{ArbiterConfig{}};
  SteadyTime t{};
  a.submit(CommandSource::kMission, {0.2, 0.0}, t);
  a.submit(CommandSource::kTeleop, {-0.2, 0.0}, t);
  EXPECT_EQ(a.update(t, active()).selected, CommandSource::kMission);
  a.set_teleop_authorized(true);
  t += 20ms;
  a.submit(CommandSource::kMission, {0.2, 0.0}, t);
  a.submit(CommandSource::kTeleop, {-0.2, 0.0}, t);
  EXPECT_EQ(a.update(t, active()).selected, CommandSource::kTeleop);
}

TEST(Arbiter, StaleSourceIsIgnored) {
  CommandArbiter a{ArbiterConfig{}};
  SteadyTime t{};
  drive(a, CommandSource::kMission, {0.3, 0.0}, t, 1000);
  t += 300ms;  // source silent for longer than source_timeout
  const auto out = a.update(t, active());
  EXPECT_FALSE(out.selected.has_value());
  EXPECT_EQ(out.inhibit, InhibitReason::kNoSource);
  EXPECT_LT(std::abs(out.twist.v), 0.3) << "decelerates towards zero";
}

TEST(Arbiter, InhibitsWinInPrecedenceOrderAndResetTheRamp) {
  CommandArbiter a{ArbiterConfig{}};
  SteadyTime t{};
  drive(a, CommandSource::kMission, {0.5, 0.0}, t, 2000);
  a.submit(CommandSource::kMission, {0.5, 0.0}, t);
  auto out = a.update(t, Inhibits{true, true, false, 1.0});
  EXPECT_EQ(out.inhibit, InhibitReason::kEstop);
  EXPECT_EQ(out.twist.v, 0.0) << "inhibit is immediate";
  out = a.update(t + 20ms, Inhibits{false, true, true, 1.0});
  EXPECT_EQ(out.inhibit, InhibitReason::kFault);
  out = a.update(t + 40ms, Inhibits{false, false, false, 1.0});
  EXPECT_EQ(out.inhibit, InhibitReason::kNotActive);
  t += 60ms;
  a.submit(CommandSource::kMission, {0.5, 0.0}, t);
  out = a.update(t, active());
  EXPECT_LT(out.twist.v, 0.05) << "after release the ramp starts again from zero";
}

TEST(Arbiter, NonFiniteCommandsNeverReachTheOutput) {
  CommandArbiter a{ArbiterConfig{}};
  SteadyTime t{};
  EXPECT_FALSE(a.submit(CommandSource::kMission, {std::nan(""), 0.0}, t));
  EXPECT_FALSE(
      a.submit(CommandSource::kMission, {0.0, std::numeric_limits<double>::infinity()}, t));
  EXPECT_EQ(a.rejected_non_finite(), 2u);
  EXPECT_FALSE(a.update(t, active()).selected.has_value());
}

TEST(Arbiter, VelocityAndWheelLimitsApplyToEverySource) {
  ArbiterConfig cfg;
  cfg.max_wheel_rad_s = 8.0;
  CommandArbiter a{cfg};
  a.set_teleop_authorized(true);
  SteadyTime t{};
  const auto out = drive(a, CommandSource::kTeleop, {5.0, 5.0}, t, 4000);
  EXPECT_LE(std::abs(out.wheels.left_rad_s), 8.0 + 1e-9);
  EXPECT_LE(std::abs(out.wheels.right_rad_s), 8.0 + 1e-9);
  EXPECT_LE(out.twist.v, cfg.max_linear_m_s + 1e-9);
  EXPECT_TRUE(out.limited);
}

TEST(Arbiter, ProtectiveScaleZeroStopsImmediately) {
  CommandArbiter a{ArbiterConfig{}};
  SteadyTime t{};
  drive(a, CommandSource::kMission, {0.6, 0.3}, t, 2000);
  a.submit(CommandSource::kMission, {0.6, 0.3}, t);
  const auto out = a.update(t, Inhibits{false, false, true, 0.0});
  EXPECT_EQ(out.twist.v, 0.0);
  EXPECT_EQ(out.twist.w, 0.0);
}

namespace {
std::vector<float> scan_with_obstacle(double angle, double range, std::size_t n = 360) {
  std::vector<float> r(n, 9.0f);
  const double inc = 2.0 * 3.14159265358979 / static_cast<double>(n);
  const auto idx = static_cast<std::size_t>(std::lround((angle + 3.14159265358979) / inc)) % n;
  r[idx] = static_cast<float>(range);
  return r;
}
ScanView view(const std::vector<float>& r) {
  return ScanView{r.data(), r.size(), -3.14159265358979, 2.0 * 3.14159265358979 / r.size(),
                  0.12,     10.0};
}
}  // namespace

TEST(ProtectiveField, ObstacleAheadScalesThenStops) {
  ProtectiveFieldConfig cfg;
  auto far = scan_with_obstacle(0.0, 3.0);
  EXPECT_DOUBLE_EQ(evaluate_protective_field(cfg, view(far), 1.0).scale, 1.0);
  auto mid = scan_with_obstacle(0.0, 0.6);  // clearance = 0.18 + 0.6 - 0.35 = 0.43
  const auto m = evaluate_protective_field(cfg, view(mid), 1.0);
  EXPECT_GT(m.scale, 0.0);
  EXPECT_LT(m.scale, 1.0);
  auto near = scan_with_obstacle(0.0, 0.3);  // clearance 0.13 < stop distance
  EXPECT_DOUBLE_EQ(evaluate_protective_field(cfg, view(near), 1.0).scale, 0.0);
}

TEST(ProtectiveField, ObstacleBehindDoesNotBlockForwardMotion) {
  ProtectiveFieldConfig cfg;
  auto behind = scan_with_obstacle(3.1, 0.3);
  EXPECT_DOUBLE_EQ(evaluate_protective_field(cfg, view(behind), 1.0).scale, 1.0);
  EXPECT_DOUBLE_EQ(evaluate_protective_field(cfg, view(behind), -1.0).scale, 0.0)
      << "but it blocks reversing";
}

TEST(ProtectiveField, InvalidRangesAreIgnored) {
  ProtectiveFieldConfig cfg;
  std::vector<float> r(360, std::numeric_limits<float>::quiet_NaN());
  r[180] = 0.05f;  // below range_min: invalid
  EXPECT_DOUBLE_EQ(evaluate_protective_field(cfg, view(r), 1.0).scale, 1.0);
}
