#include "rso_host/supervisor.hpp"

#include <algorithm>
#include <optional>

#include "rso_fw/firmware.h"  // rso_fw_state_t values reported in TELEMETRY

namespace rso::host {

namespace {
constexpr std::size_t kHistory = 128;

bool fw_is(std::uint8_t s, rso_fw_state_t v) { return s == static_cast<std::uint8_t>(v); }
}  // namespace

std::string_view to_string(SupervisorState s) noexcept {
  switch (s) {
    case SupervisorState::kBoot:
      return "BOOT";
    case SupervisorState::kDisarmed:
      return "DISARMED";
    case SupervisorState::kArming:
      return "ARMING";
    case SupervisorState::kActive:
      return "ACTIVE";
    case SupervisorState::kDegraded:
      return "DEGRADED";
    case SupervisorState::kStopping:
      return "STOPPING";
    case SupervisorState::kFaultLatched:
      return "FAULT_LATCHED";
    case SupervisorState::kEstopRequested:
      return "E_STOP_REQUESTED";
  }
  return "UNKNOWN";
}

std::string_view to_string(HostFault f) noexcept {
  switch (f) {
    case HostFault::kMcuLinkLost:
      return "MCU_LINK_LOST";
    case HostFault::kFirmwareFault:
      return "FIRMWARE_FAULT";
    case HostFault::kFirmwareUnexpected:
      return "FIRMWARE_UNEXPECTED_STATE";
    case HostFault::kLidarStale:
      return "LIDAR_STALE";
    case HostFault::kOdometryStale:
      return "ODOMETRY_STALE";
    case HostFault::kLocalizationLost:
      return "LOCALIZATION_LOST";
    case HostFault::kArmFailed:
      return "ARM_FAILED";
    case HostFault::kVersionMismatch:
      return "VERSION_MISMATCH";
    case HostFault::kOperatorEstop:
      return "OPERATOR_ESTOP";
  }
  return "UNKNOWN";
}

void SafetySupervisor::go(SteadyTime now, SupervisorState s, std::string_view reason) {
  if (s == state_) return;
  if (transitions_.size() >= kHistory) transitions_.pop_front();
  transitions_.push_back({now, state_, s, reason});
  state_ = s;
  entered_ = now;
  stop_sent_ = false;
}

void SafetySupervisor::latch(SteadyTime now, HostFault f, std::uint32_t fw_faults) {
  const std::uint32_t bit = 1u << static_cast<unsigned>(f);
  if (f != HostFault::kArmFailed) faults_ |= bit;  // ARM failures are recorded, not latched
  if (fault_log_.size() >= kHistory) fault_log_.pop_front();
  fault_log_.push_back({now, f, state_, fw_faults});
}

bool SafetySupervisor::causes_present(const SupervisorInputs& in) const noexcept {
  return !in.link_connected || !in.telemetry_fresh || in.version_mismatch ||
         (has(HostFault::kLidarStale) && !in.lidar_fresh) ||
         (has(HostFault::kOdometryStale) && !in.odometry_fresh) ||
         (has(HostFault::kLocalizationLost) && !in.localization_ok);
}

SupervisorOutputs SafetySupervisor::update(SteadyTime now, const SupervisorInputs& in,
                                           const OperatorRequest& op) {
  SupervisorOutputs out;
  auto request = [&](rso_msg_type_t t) { out.transport_requests.push_back(t); };

  // Highest precedence: operator emergency stop, from any state.
  if (op.estop && state_ != SupervisorState::kEstopRequested) {
    latch(now, HostFault::kOperatorEstop, in.fw_faults);
    go(now, SupervisorState::kEstopRequested, "operator estop");
  }
  if (in.version_mismatch && !has(HostFault::kVersionMismatch)) {
    latch(now, HostFault::kVersionMismatch, in.fw_faults);
    if (state_ != SupervisorState::kEstopRequested)
      go(now, SupervisorState::kFaultLatched, "version");
  }

  const bool armed_state = state_ == SupervisorState::kActive ||
                           state_ == SupervisorState::kDegraded ||
                           state_ == SupervisorState::kArming;
  if (armed_state) {
    // Monitors that end motion authority and latch.
    std::optional<HostFault> f;
    if (!in.link_connected || !in.telemetry_fresh)
      f = HostFault::kMcuLinkLost;
    else if (fw_is(in.fw_state, RSO_FW_FAULT_LATCHED) || fw_is(in.fw_state, RSO_FW_ESTOP))
      f = HostFault::kFirmwareFault;
    else if (state_ != SupervisorState::kArming && !fw_is(in.fw_state, RSO_FW_ACTIVE))
      f = HostFault::kFirmwareUnexpected;
    else if (!in.lidar_fresh)
      f = HostFault::kLidarStale;
    else if (!in.odometry_fresh)
      f = HostFault::kOdometryStale;
    else if (!in.localization_ok)
      f = HostFault::kLocalizationLost;
    if (f) {
      latch(now, *f, in.fw_faults);
      go(now, SupervisorState::kFaultLatched, to_string(*f));
    }
  }

  switch (state_) {
    case SupervisorState::kBoot:
      if (in.link_connected && in.telemetry_fresh) go(now, SupervisorState::kDisarmed, "link up");
      break;

    case SupervisorState::kDisarmed:
      if (op.arm) {
        if (!in.link_connected || !in.telemetry_fresh)
          last_refusal_ = "no firmware link";
        else if (!fw_is(in.fw_state, RSO_FW_DISARMED))
          last_refusal_ = "firmware not DISARMED";
        else if (faults_ != 0u)
          last_refusal_ = "host fault latched";
        else if (!in.lidar_fresh)
          last_refusal_ = "lidar not fresh";
        else if (!in.odometry_fresh)
          last_refusal_ = "odometry not fresh";
        else if (!in.localization_ok)
          last_refusal_ = "localization not healthy";
        else {
          last_refusal_ = {};
          request(RSO_MSG_ARM);
          go(now, SupervisorState::kArming, "operator arm");
        }
      }
      break;

    case SupervisorState::kArming:
      if (fw_is(in.fw_state, RSO_FW_ACTIVE)) {
        go(now, SupervisorState::kActive, "firmware active");
      } else if (now - entered_ > cfg_.arm_timeout) {
        latch(now, HostFault::kArmFailed, in.fw_faults);
        request(RSO_MSG_DISARM);  // make sure a late ARM cannot leave the firmware active
        go(now, SupervisorState::kDisarmed, "arm timeout");
      }
      break;

    case SupervisorState::kActive:
    case SupervisorState::kDegraded:
      if (op.disarm) {
        request(RSO_MSG_DISARM);
        go(now, SupervisorState::kStopping, "operator disarm");
        break;
      }
      go(now, in.protective_scale < 1.0 ? SupervisorState::kDegraded : SupervisorState::kActive,
         in.protective_scale < 1.0 ? "protective field" : "field clear");
      break;

    case SupervisorState::kStopping:
      if (fw_is(in.fw_state, RSO_FW_ACTIVE)) request(RSO_MSG_DISARM);  // idempotent resend
      if (fw_is(in.fw_state, RSO_FW_DISARMED)) {
        go(now, SupervisorState::kDisarmed, "stopped");
      } else if (now - entered_ > cfg_.stop_timeout) {
        request(RSO_MSG_ESTOP);  // the controlled stop did not complete: escalate
        latch(now, HostFault::kFirmwareUnexpected, in.fw_faults);
        go(now, SupervisorState::kFaultLatched, "stop timeout");
      }
      break;

    case SupervisorState::kFaultLatched:
      // Controlled stop while the firmware is still active; resent each cycle so a lost frame
      // cannot leave it running (DISARM is idempotent).
      if (fw_is(in.fw_state, RSO_FW_ACTIVE)) request(RSO_MSG_DISARM);
      if (op.clear) {
        if (causes_present(in)) {
          last_refusal_ = "fault cause still present";
        } else {
          if (fw_is(in.fw_state, RSO_FW_FAULT_LATCHED) || fw_is(in.fw_state, RSO_FW_ESTOP)) {
            request(RSO_MSG_CLEAR_FAULTS);
          }
          faults_ = 0u;
          last_refusal_ = {};
          go(now, SupervisorState::kDisarmed, "operator clear");  // still needs an explicit arm
        }
      }
      break;

    case SupervisorState::kEstopRequested:
      if (!fw_is(in.fw_state, RSO_FW_ESTOP) || !stop_sent_) {
        request(RSO_MSG_ESTOP);  // until the firmware confirms ESTOP
        stop_sent_ = true;
      }
      if (op.clear) {
        if (!in.link_connected || !in.telemetry_fresh) {
          last_refusal_ = "no firmware link";
        } else {
          request(RSO_MSG_CLEAR_FAULTS);
          faults_ = 0u;
          last_refusal_ = {};
          go(now, SupervisorState::kDisarmed, "operator clear after estop");
        }
      }
      break;
  }

  const bool active = state_ == SupervisorState::kActive || state_ == SupervisorState::kDegraded;
  out.motion_authority = active && fw_is(in.fw_state, RSO_FW_ACTIVE);
  out.estop_inhibit = state_ == SupervisorState::kEstopRequested;
  out.fault_inhibit = state_ == SupervisorState::kFaultLatched;
  out.velocity_scale = out.motion_authority ? std::clamp(in.protective_scale, 0.0, 1.0) : 0.0;
  return out;
}

}  // namespace rso::host
