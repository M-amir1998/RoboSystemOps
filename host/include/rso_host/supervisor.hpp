// Host safety-oriented supervisor. It decides whether motion authority may be granted, mirrors the
// firmware state, and turns explicit operator requests into ARM / DISARM / CLEAR / ESTOP messages.
// It never arms or clears on its own. Educational and not certified; the firmware watchdog is
// the independent last line in software, and a physical E-stop is required on real hardware.
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <string_view>
#include <vector>

#include "rso_host/types.hpp"
#include "rso_proto/messages.h"

namespace rso::host {

enum class SupervisorState : std::uint8_t {
  kBoot = 0,
  kDisarmed = 1,
  kArming = 2,
  kActive = 3,
  kDegraded = 4,  // active, protective field reducing speed (not a fault)
  kStopping = 5,  // operator disarm in progress
  kFaultLatched = 6,
  kEstopRequested = 7,
};
std::string_view to_string(SupervisorState s) noexcept;

/// Stable host fault codes (bit index in fault mask).
enum class HostFault : std::uint8_t {
  kMcuLinkLost = 0,         // no telemetry within the timeout while armed
  kFirmwareFault = 1,       // firmware reported FAULT_LATCHED or ESTOP
  kFirmwareUnexpected = 2,  // firmware left ACTIVE without a host request (e.g. reset)
  kLidarStale = 3,
  kOdometryStale = 4,
  kLocalizationLost = 5,
  kArmFailed = 6,  // ARM refused or timed out (recorded, does not latch)
  kVersionMismatch = 7,
  kOperatorEstop = 8,
};
inline constexpr std::size_t kNumHostFaults = 9;
std::string_view to_string(HostFault f) noexcept;

struct SupervisorConfig {
  Duration arm_timeout{600ms};
  Duration stop_timeout{3s};
};

struct SupervisorInputs {
  bool link_connected{false};
  bool version_mismatch{false};
  bool telemetry_fresh{false};
  std::uint8_t fw_state{0};  // rso_fw_state_t as reported in TELEMETRY
  std::uint32_t fw_faults{0};
  bool lidar_fresh{false};
  bool odometry_fresh{false};
  bool localization_ok{true};    // health rule from the localization layer
  double protective_scale{1.0};  // [0,1]
};

struct OperatorRequest {
  bool arm{false};
  bool disarm{false};
  bool clear{false};
  bool estop{false};
};

struct SupervisorOutputs {
  bool motion_authority{false};
  bool estop_inhibit{false};
  bool fault_inhibit{false};
  double velocity_scale{0.0};
  std::vector<rso_msg_type_t> transport_requests{};  // to send this cycle
};

struct FaultRecord {
  SteadyTime t{};
  HostFault fault{};
  SupervisorState state_before{};
  std::uint32_t fw_faults{0};
};

struct Transition {
  SteadyTime t{};
  SupervisorState from{};
  SupervisorState to{};
  std::string_view reason{};
};

class SafetySupervisor {
 public:
  explicit SafetySupervisor(SupervisorConfig cfg = {}) : cfg_(cfg) {}

  SupervisorOutputs update(SteadyTime now, const SupervisorInputs& in, const OperatorRequest& op);

  [[nodiscard]] SupervisorState state() const noexcept { return state_; }
  [[nodiscard]] std::uint32_t fault_mask() const noexcept { return faults_; }
  [[nodiscard]] bool has(HostFault f) const noexcept {
    return (faults_ & (1u << static_cast<unsigned>(f))) != 0u;
  }
  /// Bounded histories for diagnostics and reports (oldest dropped first).
  [[nodiscard]] const std::deque<FaultRecord>& fault_history() const noexcept { return fault_log_; }
  [[nodiscard]] const std::deque<Transition>& transitions() const noexcept { return transitions_; }
  [[nodiscard]] std::string_view last_refusal() const noexcept { return last_refusal_; }

 private:
  void go(SteadyTime now, SupervisorState s, std::string_view reason);
  void latch(SteadyTime now, HostFault f, std::uint32_t fw_faults);
  [[nodiscard]] bool causes_present(const SupervisorInputs& in) const noexcept;

  SupervisorConfig cfg_;
  SupervisorState state_{SupervisorState::kBoot};
  std::uint32_t faults_{0};
  SteadyTime entered_{};
  bool stop_sent_{false};
  std::deque<FaultRecord> fault_log_{};
  std::deque<Transition> transitions_{};
  std::string_view last_refusal_{};
};

}  // namespace rso::host
