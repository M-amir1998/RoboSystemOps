#include "rso_host/arbiter.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace rso::host {

bool CommandArbiter::submit(CommandSource s, Twist2D cmd, SteadyTime stamp) noexcept {
  if (!finite(cmd)) {
    ++rejected_;
    return false;
  }
  auto& slot = slots_[static_cast<std::size_t>(s)];
  slot.cmd = cmd;
  slot.stamp = stamp;
  slot.valid = true;
  return true;
}

namespace {
double clamp_abs(double x, double limit, bool& limited) {
  if (x > limit) {
    limited = true;
    return limit;
  }
  if (x < -limit) {
    limited = true;
    return -limit;
  }
  return x;
}
double rate_limit(double target, double current, double max_step, bool& limited) {
  const double d = target - current;
  if (d > max_step) {
    limited = true;
    return current + max_step;
  }
  if (d < -max_step) {
    limited = true;
    return current - max_step;
  }
  return target;
}
}  // namespace

ArbiterOutput CommandArbiter::update(SteadyTime now, const Inhibits& inh) noexcept {
  ArbiterOutput out;
  const double dt = last_update_ ? std::clamp(to_seconds(now - *last_update_), 0.0, 0.1) : 0.0;
  last_update_ = now;

  auto hold_zero = [&](InhibitReason r) {
    out.inhibit = r;
    last_out_ = {};  // after release the ramp restarts from zero
    return out;
  };
  if (inh.estop) return hold_zero(InhibitReason::kEstop);
  if (inh.fault) return hold_zero(InhibitReason::kFault);
  if (!inh.active) return hold_zero(InhibitReason::kNotActive);

  auto fresh = [&](CommandSource s) {
    const auto& slot = slots_[static_cast<std::size_t>(s)];
    return slot.valid && now >= slot.stamp && (now - slot.stamp) <= cfg_.source_timeout;
  };
  if (teleop_authorized_ && fresh(CommandSource::kTeleop)) {
    out.selected = CommandSource::kTeleop;
  } else if (fresh(CommandSource::kMission)) {
    out.selected = CommandSource::kMission;
  }
  Twist2D target{};
  if (out.selected) {
    target = slots_[static_cast<std::size_t>(*out.selected)].cmd;
  } else {
    out.inhibit = InhibitReason::kNoSource;
  }

  bool limited = false;
  const double scale =
      std::isfinite(inh.velocity_scale) ? std::clamp(inh.velocity_scale, 0.0, 1.0) : 0.0;
  if (scale < 1.0 && (target.v != 0.0 || target.w != 0.0)) limited = true;
  target.v = clamp_abs(target.v * scale, cfg_.max_linear_m_s, limited);
  target.w =
      clamp_abs(target.w, cfg_.max_angular_rad_s, limited);  // turning in place stays allowed
  if (scale == 0.0) target.w = 0.0;  // full protective stop also stops rotation

  Twist2D cmd{rate_limit(target.v, last_out_.v, cfg_.max_linear_accel_m_s2 * dt, limited),
              rate_limit(target.w, last_out_.w, cfg_.max_angular_accel_rad_s2 * dt, limited)};
  // A protective-field stop is not rate limited: it must take effect immediately.
  if (scale == 0.0) cmd = {};

  WheelSpeeds wheels = inverse_kinematics(cfg_.geometry, cmd);
  const WheelSpeeds capped = limit_wheel_speeds(wheels, cfg_.max_wheel_rad_s);
  if (capped.left_rad_s != wheels.left_rad_s || capped.right_rad_s != wheels.right_rad_s) {
    limited = true;
    cmd = forward_kinematics(cfg_.geometry, capped);
  }
  last_out_ = cmd;
  out.twist = cmd;
  out.wheels = capped;
  out.limited = limited;
  return out;
}

FieldResult evaluate_protective_field(const ProtectiveFieldConfig& cfg, const ScanView& scan,
                                      double direction_sign) noexcept {
  FieldResult r;
  if (scan.ranges == nullptr || scan.count == 0 || direction_sign == 0.0) {
    return r;  // no motion along x requested: nothing to protect against
  }
  const double heading = direction_sign > 0.0 ? 0.0 : std::numbers::pi;
  for (std::size_t i = 0; i < scan.count; ++i) {
    const double range = static_cast<double>(scan.ranges[i]);  // float scan, double math
    if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) continue;
    const double a = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    // Point in base_link.
    const double px = cfg.sensor_x_m + range * std::cos(a);
    const double py = range * std::sin(a);
    const double bearing = std::atan2(py, px);
    if (std::abs(wrap_angle(bearing - heading)) > cfg.half_angle_rad) continue;
    ++r.points_in_sector;
    r.min_clearance_m = std::min(r.min_clearance_m, std::hypot(px, py) - cfg.robot_radius_m);
  }
  if (r.min_clearance_m <= cfg.stop_distance_m) {
    r.scale = 0.0;
  } else if (r.min_clearance_m < cfg.slow_distance_m) {
    r.scale =
        (r.min_clearance_m - cfg.stop_distance_m) / (cfg.slow_distance_m - cfg.stop_distance_m);
  }
  return r;
}

}  // namespace rso::host
