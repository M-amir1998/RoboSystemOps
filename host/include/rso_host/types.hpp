// Common host-side value types. Time is always *steady* (monotonic) time passed explicitly by the
// caller; no host library reads a clock itself, so behaviour is deterministic in SIL and a ROS
// clock jump can never affect a timeout.
#pragma once

#include <chrono>
#include <cmath>
#include <numbers>

namespace rso::host {

using Duration = std::chrono::nanoseconds;
/// Monotonic time since an arbitrary epoch (std::chrono::steady_clock in production, the
/// simulation scheduler in SIL). Never ROS time, never wall-clock time.
using SteadyTime = std::chrono::nanoseconds;

using namespace std::chrono_literals;

constexpr double to_seconds(Duration d) noexcept {
  return std::chrono::duration<double>(d).count();
}

struct Twist2D {
  double v{0.0};  ///< m/s, +x forward
  double w{0.0};  ///< rad/s, +z counter-clockwise
};

struct Pose2D {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};  ///< rad, wrapped to (-pi, pi]
};

inline double wrap_angle(double a) noexcept {
  a = std::fmod(a + std::numbers::pi, 2.0 * std::numbers::pi);
  if (a <= 0.0) a += 2.0 * std::numbers::pi;
  return a - std::numbers::pi;
}

inline bool finite(const Twist2D& t) noexcept { return std::isfinite(t.v) && std::isfinite(t.w); }

}  // namespace rso::host
