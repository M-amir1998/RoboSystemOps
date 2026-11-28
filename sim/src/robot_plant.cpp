#include "rso_sim/robot_plant.hpp"

#include <cmath>
#include <limits>
#include <numbers>

namespace rso::sim {

RobotPlant::RobotPlant(const PlantConfig& cfg, GroundTruth start)
    : cfg_(cfg), left_(cfg.motor), right_(cfg.motor), truth_(start) {}

std::vector<Vec2> RobotPlant::footprint_world() const {
  const double c = std::cos(truth_.yaw), s = std::sin(truth_.yaw);
  std::vector<Vec2> out;
  out.reserve(cfg_.footprint.size());
  for (const auto& p : cfg_.footprint) {
    out.push_back({truth_.x + c * p.x - s * p.y, truth_.y + s * p.x + c * p.y});
  }
  return out;
}

void RobotPlant::step(double duty_left, double duty_right, bool driver_enabled, double dt_s,
                      Prng& rng, const World& world) {
  left_.step(duty_left, driver_enabled, dt_s);
  right_.step(duty_right, driver_enabled, dt_s);
  const double rl = cfg_.wheel_radius_m * (1.0 + cfg_.radius_error_left);
  const double rr = cfg_.wheel_radius_m * (1.0 + cfg_.radius_error_right);
  double vl = left_.speed_rad_s() * rl;
  double vr = right_.speed_rad_s() * rr;
  if (cfg_.slip_std > 0.0) {
    vl *= 1.0 + rng.normal(0.0, cfg_.slip_std);
    vr *= 1.0 + rng.normal(0.0, cfg_.slip_std);
  }
  const double v = (vl + vr) / 2.0;
  const double w = (vr - vl) / cfg_.track_width_m;
  const GroundTruth before = truth_;
  truth_.x += v * std::cos(truth_.yaw + w * dt_s / 2.0) * dt_s;
  truth_.y += v * std::sin(truth_.yaw + w * dt_s / 2.0) * dt_s;
  truth_.yaw = std::remainder(truth_.yaw + w * dt_s, 2.0 * std::numbers::pi);
  truth_.v = v;
  truth_.w = w;
  // A colliding move is rejected: the body stays put (the wheels keep turning, i.e. they slip).
  // Collisions are counted for evaluation only.
  in_collision_ = world.collides(footprint_world());
  if (in_collision_) {
    truth_ = before;
    truth_.v = 0.0;
    truth_.w = 0.0;
    ++collision_steps_;
  }
}

Scan RobotPlant::scan(const World& world, double stamp_s, Prng& rng) const {
  Scan s;
  const auto& l = cfg_.lidar;
  s.stamp_s = stamp_s;
  s.angle_min = -std::numbers::pi;
  s.angle_increment = 2.0 * std::numbers::pi / l.samples;
  s.range_min = l.range_min_m;
  s.range_max = l.range_max_m;
  s.ranges.resize(static_cast<std::size_t>(l.samples));
  const double c = std::cos(truth_.yaw), sn = std::sin(truth_.yaw);
  const Vec2 origin{truth_.x + c * l.x_m - sn * l.y_m, truth_.y + sn * l.x_m + c * l.y_m};
  for (int i = 0; i < l.samples; ++i) {
    const double a = s.angle_min + i * s.angle_increment;
    double r = world.raycast(origin, truth_.yaw + a, l.range_max_m);
    if (std::isfinite(r)) {
      r += rng.normal(0.0, l.noise_std_m);
      if (r < l.range_min_m) r = l.range_min_m;
    }
    s.ranges[static_cast<std::size_t>(i)] =
        std::isfinite(r) ? static_cast<float>(r) : std::numeric_limits<float>::infinity();
  }
  return s;
}

double RobotPlant::gyro_z(Prng& rng) const {
  return truth_.w + cfg_.gyro_bias_rad_s + rng.normal(0.0, cfg_.gyro_noise_std_rad_s);
}

}  // namespace rso::sim
