// Differential-drive robot plant for the host SIL. Ground truth is kept separately from every
// sensor output and must only be used for evaluation (never fed to estimation or control).
#pragma once

#include <cstdint>
#include <vector>

#include "rso_sim/prng.hpp"
#include "rso_sim/wheel_motor.hpp"
#include "rso_sim/world.hpp"

namespace rso::sim {

struct LidarConfig {
  double x_m{0.18}, y_m{0.0};  // mount in base_link (no rotation)
  int samples{360};
  double range_min_m{0.12};
  double range_max_m{10.0};
  double noise_std_m{0.01};
  double rate_hz{10.0};
};

struct PlantConfig {
  WheelMotorParams motor{};
  double wheel_radius_m{0.075};
  double track_width_m{0.36};
  /// Systematic per-wheel effective radius errors (fraction): unobservable by the encoders,
  /// produce odometry heading drift.
  double radius_error_left{0.0};
  double radius_error_right{0.0};
  double slip_std{0.0};  // multiplicative white noise on ground speed per step
  double gyro_noise_std_rad_s{0.002};
  double gyro_bias_rad_s{0.001};
  LidarConfig lidar{};
  std::vector<Vec2> footprint{{0.275, 0.21}, {-0.275, 0.21}, {-0.275, -0.21}, {0.275, -0.21}};
};

struct GroundTruth {
  double x{0.0}, y{0.0}, yaw{0.0};
  double v{0.0}, w{0.0};
};

struct Scan {
  double stamp_s{0.0};
  double angle_min{0.0};
  double angle_increment{0.0};
  double range_min{0.0};
  double range_max{0.0};
  std::vector<float> ranges{};
};

class RobotPlant {
 public:
  RobotPlant(const PlantConfig& cfg, GroundTruth start);

  /// Advance by dt with the motor duties and driver enable from the firmware HAL.
  void step(double duty_left, double duty_right, bool driver_enabled, double dt_s, Prng& rng,
            const World& world);

  [[nodiscard]] Scan scan(const World& world, double stamp_s, Prng& rng) const;
  [[nodiscard]] double gyro_z(Prng& rng) const;
  [[nodiscard]] std::vector<Vec2> footprint_world() const;

  [[nodiscard]] const GroundTruth& truth() const noexcept { return truth_; }
  [[nodiscard]] WheelMotor& left() noexcept { return left_; }
  [[nodiscard]] WheelMotor& right() noexcept { return right_; }
  [[nodiscard]] const WheelMotor& left() const noexcept { return left_; }
  [[nodiscard]] const WheelMotor& right() const noexcept { return right_; }
  [[nodiscard]] std::uint64_t collision_steps() const noexcept { return collision_steps_; }
  [[nodiscard]] bool in_collision() const noexcept { return in_collision_; }
  [[nodiscard]] const PlantConfig& config() const noexcept { return cfg_; }

 private:
  PlantConfig cfg_;
  WheelMotor left_;
  WheelMotor right_;
  GroundTruth truth_;
  std::uint64_t collision_steps_{0};
  bool in_collision_{false};
};

}  // namespace rso::sim
