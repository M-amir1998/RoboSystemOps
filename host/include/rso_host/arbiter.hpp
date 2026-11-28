// Command arbitration: the single point where velocity sources meet. Every source passes the
// same limits; inhibits (estop, fault, not-armed) always win. Output goes to the supervisor and
// then to the transport; nothing else may command the wheels.
//
// Priority: emergency inhibit > fault inhibit > authorized teleop override > mission/navigation.
#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include "rso_host/kinematics.hpp"
#include "rso_host/types.hpp"

namespace rso::host {

enum class CommandSource : std::uint8_t { kTeleop = 0, kMission = 1 };
inline constexpr std::size_t kNumSources = 2;

enum class InhibitReason : std::uint8_t {
  kNone = 0,
  kEstop = 1,
  kFault = 2,
  kNotActive = 3,  // supervisor not ACTIVE (disarmed, stopping, ...)
  kNoSource = 4,   // no fresh source: hold zero
};

struct ArbiterConfig {
  Duration source_timeout{250ms};  // a source older than this is ignored
  double max_linear_m_s{0.8};
  double max_angular_rad_s{1.5};
  double max_linear_accel_m_s2{0.8};
  double max_angular_accel_rad_s2{3.0};
  double max_wheel_rad_s{12.0};
  DiffDriveGeometry geometry{};
};

struct Inhibits {
  bool estop{false};
  bool fault{false};
  bool active{false};          // supervisor grants motion authority
  double velocity_scale{1.0};  // [0, 1] from the protective field / degraded mode
};

struct ArbiterOutput {
  Twist2D twist{};
  WheelSpeeds wheels{};
  std::optional<CommandSource> selected{};
  InhibitReason inhibit{InhibitReason::kNone};
  bool limited{false};  // any limit (velocity, accel, wheel) changed the request
};

class CommandArbiter {
 public:
  explicit CommandArbiter(ArbiterConfig cfg) : cfg_(cfg) {}

  /// Returns false (and counts) for non-finite commands; they never reach the output.
  bool submit(CommandSource s, Twist2D cmd, SteadyTime stamp) noexcept;
  /// Teleop overrides the mission only while explicitly authorized by the operator.
  void set_teleop_authorized(bool authorized) noexcept { teleop_authorized_ = authorized; }
  ArbiterOutput update(SteadyTime now, const Inhibits& inhibits) noexcept;

  [[nodiscard]] std::uint64_t rejected_non_finite() const noexcept { return rejected_; }
  [[nodiscard]] const ArbiterConfig& config() const noexcept { return cfg_; }

 private:
  struct Slot {
    Twist2D cmd{};
    SteadyTime stamp{};
    bool valid{false};
  };
  ArbiterConfig cfg_;
  std::array<Slot, kNumSources> slots_{};
  bool teleop_authorized_{false};
  Twist2D last_out_{};
  std::optional<SteadyTime> last_update_{};
  std::uint64_t rejected_{0};
};

/// Protective field from a planar scan: scales the forward/backward speed down to zero as an
/// obstacle in the direction of travel approaches. A bounded, local safety layer; it does not
/// replace the navigation costmaps.
struct ProtectiveFieldConfig {
  double robot_radius_m{0.35};   // circumscribed footprint radius
  double stop_distance_m{0.25};  // clearance beyond the footprint at which motion stops
  double slow_distance_m{0.90};  // clearance at which slowdown begins
  double half_angle_rad{0.6};    // sector half-width around the direction of travel
  double sensor_x_m{0.18};       // scanner position in base_link (no rotation assumed)
};

struct ScanView {
  const float* ranges{nullptr};
  std::size_t count{0};
  double angle_min{0.0};
  double angle_increment{0.0};
  double range_min{0.0};
  double range_max{0.0};
};

struct FieldResult {
  double scale{1.0};            // [0, 1]
  double min_clearance_m{1e9};  // nearest obstacle in the sector minus robot radius
  std::size_t points_in_sector{0};
};

FieldResult evaluate_protective_field(const ProtectiveFieldConfig& cfg, const ScanView& scan,
                                      double direction_sign) noexcept;

}  // namespace rso::host
