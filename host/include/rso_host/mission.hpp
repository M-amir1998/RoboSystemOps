// Mission management: ordered multi-station missions over an abstract Navigator. In ROS the
// Navigator wraps Nav2 NavigateToPose; in the host SIL it is a labelled roadmap test driver.
//
// Policies (docs/architecture/mission.md):
//  - bounded queue (FIFO) and bounded result history; duplicate mission ids are rejected;
//  - goals are validated (finite pose, non-negative bounded dwell, known station);
//  - a mission starts only with motion authority and healthy localization;
//  - losing motion authority aborts the active mission (SAFETY_ABORT). Nothing resumes by itself:
//    after the operator re-arms, a new mission must be submitted;
//  - navigation failures are retried a bounded number of times, then the mission fails with an
//    explicit category.
#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "rso_host/types.hpp"

namespace rso::host {

enum class NavStatus : std::uint8_t {
  kIdle,
  kRunning,
  kSucceeded,
  kFailedNoPath,   // goal unreachable on the map / roadmap
  kFailedBlocked,  // repeatedly no progress (obstacle) after bounded replanning
};

class Navigator {
 public:
  virtual ~Navigator() = default;
  virtual void start(const Pose2D& goal, SteadyTime now) = 0;
  /// Advance; writes the requested body velocity into `cmd` while running.
  virtual NavStatus update(SteadyTime now, const Pose2D& pose, Twist2D& cmd) = 0;
  virtual void cancel() = 0;
};

enum class MissionState : std::uint8_t {
  kQueued,
  kNavigating,
  kDwelling,
  kCompleted,
  kCanceled,
  kFailed,
};
std::string_view to_string(MissionState s) noexcept;

enum class MissionError : std::uint8_t {
  kNone,
  kNavigationNoPath,
  kNavigationBlocked,
  kWaypointTimeout,
  kSafetyAbort,
  kCanceled,
};
std::string_view to_string(MissionError e) noexcept;

enum class SubmitResult : std::uint8_t {
  kAccepted,
  kInvalidId,
  kDuplicateId,
  kEmptyMission,
  kInvalidWaypoint,
  kQueueFull,
};
std::string_view to_string(SubmitResult r) noexcept;

struct Waypoint {
  std::string station;
  Pose2D pose{};
  double dwell_s{0.0};
};

struct Mission {
  std::string id;
  std::vector<Waypoint> waypoints;
};

struct MissionStatus {
  std::string id;
  MissionState state{MissionState::kQueued};
  MissionError error{MissionError::kNone};
  std::size_t waypoint_index{0};
  std::size_t waypoint_count{0};
  std::uint32_t retries{0};
  SteadyTime submitted{};
  std::optional<SteadyTime> started{};
  std::optional<SteadyTime> finished{};
};

struct MissionConfig {
  std::size_t queue_capacity{8};
  std::size_t history_capacity{32};
  std::uint32_t max_retries_per_waypoint{2};
  Duration waypoint_timeout{120s};
  double max_dwell_s{600.0};
};

struct MissionEvent {
  SteadyTime t{};
  std::string id;
  MissionState state{};
  MissionError error{};
  std::size_t waypoint_index{0};
  std::string detail;
};

class MissionManager {
 public:
  MissionManager(Navigator& nav, MissionConfig cfg = {}) : nav_(nav), cfg_(cfg) {}

  SubmitResult submit(Mission m, SteadyTime now);
  /// Cancels a queued or active mission. Returns false for unknown/finished ids.
  bool cancel(std::string_view id, SteadyTime now);
  /// One control cycle. Returns the mission velocity request (zero when idle/dwelling).
  Twist2D update(SteadyTime now, const Pose2D& pose, bool motion_authority, bool localization_ok);

  [[nodiscard]] const std::optional<MissionStatus>& active() const noexcept { return active_; }
  [[nodiscard]] const std::deque<MissionStatus>& queue() const noexcept { return queued_status_; }
  [[nodiscard]] const std::deque<MissionStatus>& history() const noexcept { return history_; }
  [[nodiscard]] std::optional<MissionStatus> find(std::string_view id) const;
  std::vector<MissionEvent> take_events();

 private:
  void emit(SteadyTime now, const MissionStatus& s, std::string detail);
  void finish(SteadyTime now, MissionState st, MissionError err, std::string detail);
  void start_waypoint(SteadyTime now);
  [[nodiscard]] bool id_known(std::string_view id) const;

  Navigator& nav_;
  MissionConfig cfg_;
  std::deque<Mission> queued_{};
  std::deque<MissionStatus> queued_status_{};
  std::optional<Mission> active_mission_{};
  std::optional<MissionStatus> active_{};
  std::deque<MissionStatus> history_{};
  std::vector<MissionEvent> events_{};
  SteadyTime waypoint_started_{};
  SteadyTime dwell_until_{};
};

}  // namespace rso::host
