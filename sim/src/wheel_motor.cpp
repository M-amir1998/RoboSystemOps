#include "rso_sim/wheel_motor.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace rso::sim {

double WheelMotor::steady_state_speed(double duty) const noexcept {
  if (!std::isfinite(duty)) {
    return 0.0;
  }
  const double d = std::clamp(duty, -1.0, 1.0);
  const double mag = std::max(0.0, std::abs(d) - p_.deadband_duty) / (1.0 - p_.deadband_duty);
  const double s = (d >= 0.0) ? 1.0 : -1.0;
  return static_cast<double>(p_.motor_sign) * s * mag * p_.no_load_speed_rad_s * load_factor_;
}

void WheelMotor::step(double duty, bool driver_enabled, double dt_s, Prng* rng) {
  if (!(dt_s > 0.0)) {
    return;
  }
  if (stalled_) {
    speed_ = 0.0;
  } else {
    const double target = driver_enabled ? steady_state_speed(duty) : 0.0;
    const double a = 1.0 - std::exp(-dt_s / p_.time_constant_s);  // exact first-order step
    speed_ += a * (target - speed_);
    if (rng != nullptr && p_.speed_noise_rad_s > 0.0) {
      speed_ += rng->normal(0.0, p_.speed_noise_rad_s);
    }
  }
  angle_ += speed_ * dt_s;
  if (!frozen_) {
    const double counts = angle_ / (2.0 * std::numbers::pi) * p_.counts_per_rev;
    count_ = static_cast<std::int64_t>(std::floor(counts)) * p_.encoder_sign;
  }
}

}  // namespace rso::sim
