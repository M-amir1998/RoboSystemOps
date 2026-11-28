#include <gtest/gtest.h>

#include <algorithm>

#include "rso_fw/firmware.h"
#include "rso_host/supervisor.hpp"

using namespace rso::host;

namespace {

SupervisorInputs healthy(rso_fw_state_t fw) {
  SupervisorInputs in;
  in.link_connected = true;
  in.telemetry_fresh = true;
  in.fw_state = static_cast<std::uint8_t>(fw);
  in.lidar_fresh = true;
  in.odometry_fresh = true;
  in.localization_ok = true;
  return in;
}

bool requested(const SupervisorOutputs& o, rso_msg_type_t t) {
  return std::find(o.transport_requests.begin(), o.transport_requests.end(), t) !=
         o.transport_requests.end();
}

// Bring a supervisor to ACTIVE with the firmware cooperating.
SteadyTime arm(SafetySupervisor& s) {
  SteadyTime t{};
  s.update(t, healthy(RSO_FW_DISARMED), {});
  t += 20ms;
  const auto o = s.update(t, healthy(RSO_FW_DISARMED), OperatorRequest{true, false, false, false});
  EXPECT_TRUE(requested(o, RSO_MSG_ARM));
  t += 20ms;
  s.update(t, healthy(RSO_FW_ACTIVE), {});
  EXPECT_EQ(s.state(), SupervisorState::kActive);
  return t;
}

}  // namespace

TEST(Supervisor, BootsWithoutMotionAuthority) {
  SafetySupervisor s;
  auto o = s.update(0ms, SupervisorInputs{}, {});
  EXPECT_EQ(s.state(), SupervisorState::kBoot);
  EXPECT_FALSE(o.motion_authority);
  o = s.update(20ms, healthy(RSO_FW_DISARMED), {});
  EXPECT_EQ(s.state(), SupervisorState::kDisarmed);
  EXPECT_FALSE(o.motion_authority);
}

TEST(Supervisor, NeverArmsWithoutOperatorRequest) {
  SafetySupervisor s;
  for (int i = 0; i < 500; ++i) {
    const auto o = s.update(std::chrono::milliseconds(20 * i), healthy(RSO_FW_DISARMED), {});
    ASSERT_FALSE(requested(o, RSO_MSG_ARM));
    ASSERT_FALSE(o.motion_authority);
  }
}

TEST(Supervisor, ArmPreconditionsAreChecked) {
  SafetySupervisor s;
  s.update(0ms, healthy(RSO_FW_DISARMED), {});
  auto in = healthy(RSO_FW_DISARMED);
  in.lidar_fresh = false;
  auto o = s.update(20ms, in, OperatorRequest{true, false, false, false});
  EXPECT_FALSE(requested(o, RSO_MSG_ARM));
  EXPECT_EQ(s.last_refusal(), "lidar not fresh");
  in = healthy(RSO_FW_DISARMED);
  in.localization_ok = false;
  o = s.update(40ms, in, OperatorRequest{true, false, false, false});
  EXPECT_FALSE(requested(o, RSO_MSG_ARM));
  EXPECT_EQ(s.last_refusal(), "localization not healthy");
  o = s.update(60ms, healthy(RSO_FW_FAULT_LATCHED), OperatorRequest{true, false, false, false});
  EXPECT_FALSE(requested(o, RSO_MSG_ARM));
  EXPECT_EQ(s.state(), SupervisorState::kDisarmed);
}

TEST(Supervisor, MotionAuthorityRequiresFirmwareActive) {
  SafetySupervisor s;
  const auto t = arm(s);
  EXPECT_TRUE(s.update(t + 20ms, healthy(RSO_FW_ACTIVE), {}).motion_authority);
}

TEST(Supervisor, ArmTimeoutReturnsToDisarmedAndSendsDisarm) {
  SafetySupervisor s;
  s.update(0ms, healthy(RSO_FW_DISARMED), {});
  s.update(20ms, healthy(RSO_FW_DISARMED), OperatorRequest{true, false, false, false});
  const auto o = s.update(1000ms, healthy(RSO_FW_DISARMED), {});
  EXPECT_EQ(s.state(), SupervisorState::kDisarmed);
  EXPECT_TRUE(requested(o, RSO_MSG_DISARM));
  EXPECT_EQ(s.fault_mask(), 0u) << "arm failure is recorded, not latched";
  ASSERT_FALSE(s.fault_history().empty());
  EXPECT_EQ(s.fault_history().back().fault, HostFault::kArmFailed);
}

TEST(Supervisor, TelemetryLossLatchesAndStopsFirmware) {
  SafetySupervisor s;
  auto t = arm(s);
  auto in = healthy(RSO_FW_ACTIVE);
  in.telemetry_fresh = false;
  const auto o = s.update(t + 20ms, in, {});
  EXPECT_EQ(s.state(), SupervisorState::kFaultLatched);
  EXPECT_TRUE(s.has(HostFault::kMcuLinkLost));
  EXPECT_FALSE(o.motion_authority);
  EXPECT_TRUE(o.fault_inhibit);
  EXPECT_TRUE(requested(o, RSO_MSG_DISARM));
}

TEST(Supervisor, SensorStalenessLatches) {
  for (int which = 0; which < 3; ++which) {
    SafetySupervisor s;
    const auto t = arm(s);
    auto in = healthy(RSO_FW_ACTIVE);
    if (which == 0) in.lidar_fresh = false;
    if (which == 1) in.odometry_fresh = false;
    if (which == 2) in.localization_ok = false;
    s.update(t + 20ms, in, {});
    EXPECT_EQ(s.state(), SupervisorState::kFaultLatched) << which;
  }
}

TEST(Supervisor, FirmwareFaultIsMirrored) {
  SafetySupervisor s;
  const auto t = arm(s);
  auto in = healthy(RSO_FW_FAULT_LATCHED);
  in.fw_faults = RSO_FAULT_BIT(RSO_FAULT_CMD_TIMEOUT);
  s.update(t + 20ms, in, {});
  EXPECT_TRUE(s.has(HostFault::kFirmwareFault));
  EXPECT_EQ(s.fault_history().back().fw_faults, RSO_FAULT_BIT(RSO_FAULT_CMD_TIMEOUT));
}

TEST(Supervisor, UnexpectedFirmwareDisarmLatches) {
  SafetySupervisor s;
  const auto t = arm(s);
  s.update(t + 20ms, healthy(RSO_FW_DISARMED), {});  // e.g. MCU reset or reconnect
  EXPECT_TRUE(s.has(HostFault::kFirmwareUnexpected));
}

TEST(Supervisor, ClearRequiresCausesGoneAndNeverRearms) {
  SafetySupervisor s;
  auto t = arm(s);
  auto in = healthy(RSO_FW_ACTIVE);
  in.lidar_fresh = false;
  s.update(t += 20ms, in, {});
  ASSERT_EQ(s.state(), SupervisorState::kFaultLatched);
  in.fw_state = RSO_FW_DISARMED;
  s.update(t += 20ms, in, OperatorRequest{false, false, true, false});
  EXPECT_EQ(s.state(), SupervisorState::kFaultLatched) << "lidar still stale";
  EXPECT_EQ(s.last_refusal(), "fault cause still present");
  auto o =
      s.update(t += 20ms, healthy(RSO_FW_DISARMED), OperatorRequest{false, false, true, false});
  EXPECT_EQ(s.state(), SupervisorState::kDisarmed);
  EXPECT_FALSE(requested(o, RSO_MSG_ARM));
  EXPECT_FALSE(o.motion_authority);
  for (int i = 0; i < 100; ++i) {
    o = s.update(t += 20ms, healthy(RSO_FW_DISARMED), {});
    ASSERT_FALSE(requested(o, RSO_MSG_ARM)) << "no automatic rearm";
  }
}

TEST(Supervisor, ClearForwardsClearFaultsToLatchedFirmware) {
  SafetySupervisor s;
  auto t = arm(s);
  s.update(t += 20ms, healthy(RSO_FW_FAULT_LATCHED), {});
  const auto o = s.update(t += 20ms, healthy(RSO_FW_FAULT_LATCHED),
                          OperatorRequest{false, false, true, false});
  EXPECT_TRUE(requested(o, RSO_MSG_CLEAR_FAULTS));
}

TEST(Supervisor, OperatorEstopHasPrecedenceAndRepeatsUntilConfirmed) {
  SafetySupervisor s;
  auto t = arm(s);
  auto o = s.update(t += 20ms, healthy(RSO_FW_ACTIVE), OperatorRequest{true, false, false, true});
  EXPECT_EQ(s.state(), SupervisorState::kEstopRequested);
  EXPECT_TRUE(o.estop_inhibit);
  EXPECT_TRUE(requested(o, RSO_MSG_ESTOP));
  o = s.update(t += 20ms, healthy(RSO_FW_ACTIVE), {});
  EXPECT_TRUE(requested(o, RSO_MSG_ESTOP)) << "resent until the firmware reports ESTOP";
  o = s.update(t += 20ms, healthy(RSO_FW_ESTOP), {});
  EXPECT_FALSE(requested(o, RSO_MSG_ESTOP));
  o = s.update(t += 20ms, healthy(RSO_FW_ESTOP), OperatorRequest{false, false, true, false});
  EXPECT_TRUE(requested(o, RSO_MSG_CLEAR_FAULTS));
  EXPECT_EQ(s.state(), SupervisorState::kDisarmed);
}

TEST(Supervisor, OperatorDisarmStopsAndReturnsToDisarmed) {
  SafetySupervisor s;
  auto t = arm(s);
  auto o = s.update(t += 20ms, healthy(RSO_FW_ACTIVE), OperatorRequest{false, true, false, false});
  EXPECT_TRUE(requested(o, RSO_MSG_DISARM));
  EXPECT_EQ(s.state(), SupervisorState::kStopping);
  EXPECT_FALSE(o.motion_authority);
  s.update(t += 20ms, healthy(RSO_FW_STOPPING), {});
  s.update(t += 20ms, healthy(RSO_FW_DISARMED), {});
  EXPECT_EQ(s.state(), SupervisorState::kDisarmed);
  EXPECT_EQ(s.fault_mask(), 0u);
}

TEST(Supervisor, ProtectiveFieldDegradesWithoutLatching) {
  SafetySupervisor s;
  auto t = arm(s);
  auto in = healthy(RSO_FW_ACTIVE);
  in.protective_scale = 0.4;
  auto o = s.update(t += 20ms, in, {});
  EXPECT_EQ(s.state(), SupervisorState::kDegraded);
  EXPECT_DOUBLE_EQ(o.velocity_scale, 0.4);
  EXPECT_TRUE(o.motion_authority);
  o = s.update(t += 20ms, healthy(RSO_FW_ACTIVE), {});
  EXPECT_EQ(s.state(), SupervisorState::kActive);
  EXPECT_EQ(s.fault_mask(), 0u);
}

TEST(Supervisor, HistoriesAreBounded) {
  SafetySupervisor s;
  SteadyTime t = arm(s);
  for (int i = 0; i < 1000; ++i) {
    auto in = healthy(RSO_FW_ACTIVE);
    in.protective_scale = (i % 2) ? 0.5 : 1.0;
    s.update(t += 20ms, in, {});
  }
  EXPECT_EQ(s.transitions().size(), 128u) << "1000 ACTIVE/DEGRADED toggles, capped at 128";
  EXPECT_EQ(s.fault_mask(), 0u);
}
