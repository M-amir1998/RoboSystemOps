#include "rso_host/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace rso::host {

WheelSpeeds inverse_kinematics(const DiffDriveGeometry& g, Twist2D cmd) noexcept {
  const double half = g.track_width_m / 2.0;
  return {(cmd.v - half * cmd.w) / g.wheel_radius_m, (cmd.v + half * cmd.w) / g.wheel_radius_m};
}

Twist2D forward_kinematics(const DiffDriveGeometry& g, WheelSpeeds s) noexcept {
  return {g.wheel_radius_m * (s.right_rad_s + s.left_rad_s) / 2.0,
          g.wheel_radius_m * (s.right_rad_s - s.left_rad_s) / g.track_width_m};
}

WheelSpeeds limit_wheel_speeds(WheelSpeeds s, double max_rad_s) noexcept {
  if (!std::isfinite(s.left_rad_s) || !std::isfinite(s.right_rad_s) || !(max_rad_s > 0.0)) {
    return {};
  }
  const double peak = std::max(std::abs(s.left_rad_s), std::abs(s.right_rad_s));
  if (peak <= max_rad_s) return s;
  const double k = max_rad_s / peak;
  return {s.left_rad_s * k, s.right_rad_s * k};
}

namespace {
std::int32_t wrap_delta(std::uint32_t now, std::uint32_t before) noexcept {
  const std::uint32_t d = now - before;
  return d <= 0x7FFFFFFFu ? static_cast<std::int32_t>(d) : -static_cast<std::int32_t>(~d) - 1;
}
}  // namespace

WheelOdometry::Result WheelOdometry::update(std::int32_t left_ticks, std::int32_t right_ticks,
                                            SteadyTime t) noexcept {
  const auto l = static_cast<std::uint32_t>(left_ticks);
  const auto r = static_cast<std::uint32_t>(right_ticks);
  if (!have_last_) {
    have_last_ = true;
    last_l_ = l;
    last_r_ = r;
    last_t_ = t;
    return Result::kInitialized;
  }
  if (t <= last_t_) {
    ++rejected_;  // out-of-order or duplicate sample
    return Result::kRejectedTime;
  }
  const std::int32_t dl_ticks = wrap_delta(l, last_l_);
  const std::int32_t dr_ticks = wrap_delta(r, last_r_);
  const double dt = to_seconds(t - last_t_);
  last_l_ = l;
  last_r_ = r;
  last_t_ = t;
  if (std::abs(static_cast<std::int64_t>(dl_ticks)) > max_delta_ ||
      std::abs(static_cast<std::int64_t>(dr_ticks)) > max_delta_) {
    ++rejected_;  // physically implausible: re-baseline, keep the pose
    twist_ = {};
    return Result::kRejectedJump;
  }
  const double dl = dl_ticks * rad_per_tick_ * g_.wheel_radius_m;
  const double dr = dr_ticks * rad_per_tick_ * g_.wheel_radius_m;
  const double ds = (dl + dr) / 2.0;
  const double dyaw = (dr - dl) / g_.track_width_m;
  if (std::abs(dyaw) < 1e-9) {
    pose_.x += ds * std::cos(pose_.yaw);
    pose_.y += ds * std::sin(pose_.yaw);
  } else {  // exact circular arc
    const double radius = ds / dyaw;
    pose_.x += radius * (std::sin(pose_.yaw + dyaw) - std::sin(pose_.yaw));
    pose_.y -= radius * (std::cos(pose_.yaw + dyaw) - std::cos(pose_.yaw));
  }
  pose_.yaw = wrap_angle(pose_.yaw + dyaw);
  distance_ += std::abs(ds);
  twist_ = {ds / dt, dyaw / dt};
  return Result::kOk;
}

void WheelOdometry::reset(Pose2D p) noexcept {
  pose_ = p;
  twist_ = {};
  distance_ = 0.0;
}

}  // namespace rso::host
