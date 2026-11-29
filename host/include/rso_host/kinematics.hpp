// Differential-drive kinematics (REP-103 body frame) and wheel odometry from wrapping encoder
// counts. Same equations as docs/architecture/frames_and_units.md.
#pragma once

#include <cstdint>

#include "rso_host/types.hpp"

namespace rso::host {

struct DiffDriveGeometry {
  double wheel_radius_m{0.075};
  double track_width_m{0.36};
};

struct WheelSpeeds {
  double left_rad_s{0.0};
  double right_rad_s{0.0};
};

/// w_L = (v - L w / 2) / r,  w_R = (v + L w / 2) / r
WheelSpeeds inverse_kinematics(const DiffDriveGeometry& g, Twist2D cmd) noexcept;
/// v = r (w_R + w_L) / 2,  w = r (w_R - w_L) / L
Twist2D forward_kinematics(const DiffDriveGeometry& g, WheelSpeeds s) noexcept;
/// Scale both wheels by the same factor so neither exceeds `max_rad_s`. This preserves the
/// path curvature (the robot slows down rather than changing direction).
WheelSpeeds limit_wheel_speeds(WheelSpeeds s, double max_rad_s) noexcept;

class WheelOdometry {
 public:
  enum class Result : std::uint8_t { kInitialized, kOk, kRejectedJump, kRejectedTime };

  WheelOdometry(DiffDriveGeometry g, double rad_per_tick, std::int32_t max_delta_ticks) noexcept
      : g_(g), rad_per_tick_(rad_per_tick), max_delta_(max_delta_ticks) {}

  /// Feed absolute wrapping tick counters (firmware TELEMETRY) and the receive time.
  /// Deltas are computed modulo 2^32; an implausibly large delta (glitch, firmware reset) is
  /// rejected and re-baselines without moving the pose.
  Result update(std::int32_t left_ticks, std::int32_t right_ticks, SteadyTime t) noexcept;
  void reset(Pose2D p = {}) noexcept;

  [[nodiscard]] const Pose2D& pose() const noexcept { return pose_; }
  [[nodiscard]] const Twist2D& twist() const noexcept { return twist_; }
  [[nodiscard]] double distance_m() const noexcept { return distance_; }
  [[nodiscard]] std::uint64_t rejected() const noexcept { return rejected_; }
  [[nodiscard]] bool initialized() const noexcept { return have_last_; }
  [[nodiscard]] SteadyTime last_update() const noexcept { return last_t_; }

 private:
  DiffDriveGeometry g_;
  double rad_per_tick_;
  std::int32_t max_delta_;
  bool have_last_{false};
  std::uint32_t last_l_{0};
  std::uint32_t last_r_{0};
  SteadyTime last_t_{};
  Pose2D pose_{};
  Twist2D twist_{};
  double distance_{0.0};
  std::uint64_t rejected_{0};
};

}  // namespace rso::host
