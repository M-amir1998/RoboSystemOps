// Geared DC wheel drive abstraction for SIL: first-order speed response to duty with deadband,
// saturation, optional torque limitation, process noise, and a quantized wrapping 16-bit encoder.
// It is deliberately simple (no electrical dynamics, no backlash, no thermal model) and is NOT a
// validated model of any physical motor; see docs/architecture/sil_fidelity.md.
#pragma once

#include <cstdint>

#include "rso_sim/prng.hpp"

namespace rso::sim {

struct WheelMotorParams {
  double no_load_speed_rad_s{13.6};  // at |duty| = 1
  double time_constant_s{0.08};
  double deadband_duty{0.04};
  double counts_per_rev{3200.0};  // after x4 decoding
  int motor_sign{1};              // +1: positive duty turns the wheel forward
  int encoder_sign{1};            // +1: forward rotation counts up
  double speed_noise_rad_s{0.0};  // stddev of additive speed noise per step
};

class WheelMotor {
 public:
  explicit WheelMotor(const WheelMotorParams& p) : p_(p) {}

  /// Advance by dt. A disabled driver coasts (target speed 0) regardless of duty.
  void step(double duty, bool driver_enabled, double dt_s, Prng* rng = nullptr);

  [[nodiscard]] double speed_rad_s() const noexcept { return speed_; }
  [[nodiscard]] double angle_rad() const noexcept { return angle_; }
  [[nodiscard]] std::int64_t encoder_count() const noexcept { return count_; }
  [[nodiscard]] std::uint16_t encoder_raw() const noexcept {
    return static_cast<std::uint16_t>(static_cast<std::uint64_t>(count_) & 0xFFFFu);
  }
  [[nodiscard]] const WheelMotorParams& params() const noexcept { return p_; }

  // Fault injection hooks (simulation only).
  void set_stalled(bool stalled) noexcept { stalled_ = stalled; }
  void set_encoder_frozen(bool frozen) noexcept { frozen_ = frozen; }
  void set_load_factor(double factor) noexcept { load_factor_ = factor; }  // 1 = nominal
  /// Steady-state speed the model converges to for a duty (used by tests and docs).
  [[nodiscard]] double steady_state_speed(double duty) const noexcept;

 private:
  WheelMotorParams p_;
  double speed_{0.0};
  double angle_{0.0};
  std::int64_t count_{0};
  bool stalled_{false};
  bool frozen_{false};
  double load_factor_{1.0};
};

}  // namespace rso::sim
