#include "rso_host/mission.hpp"

#include <algorithm>
#include <cmath>

namespace rso::host {

std::string_view to_string(MissionState s) noexcept {
  switch (s) {
    case MissionState::kQueued:
      return "QUEUED";
    case MissionState::kNavigating:
      return "NAVIGATING";
    case MissionState::kDwelling:
      return "DWELLING";
    case MissionState::kCompleted:
      return "COMPLETED";
    case MissionState::kCanceled:
      return "CANCELED";
    case MissionState::kFailed:
      return "FAILED";
  }
  return "UNKNOWN";
}

std::string_view to_string(MissionError e) noexcept {
  switch (e) {
    case MissionError::kNone:
      return "NONE";
    case MissionError::kNavigationNoPath:
      return "NAVIGATION_NO_PATH";
    case MissionError::kNavigationBlocked:
      return "NAVIGATION_BLOCKED";
    case MissionError::kWaypointTimeout:
      return "WAYPOINT_TIMEOUT";
    case MissionError::kSafetyAbort:
      return "SAFETY_ABORT";
    case MissionError::kCanceled:
      return "CANCELED";
  }
  return "UNKNOWN";
}

std::string_view to_string(SubmitResult r) noexcept {
  switch (r) {
    case SubmitResult::kAccepted:
      return "ACCEPTED";
    case SubmitResult::kInvalidId:
      return "INVALID_ID";
    case SubmitResult::kDuplicateId:
      return "DUPLICATE_ID";
    case SubmitResult::kEmptyMission:
      return "EMPTY_MISSION";
    case SubmitResult::kInvalidWaypoint:
      return "INVALID_WAYPOINT";
    case SubmitResult::kQueueFull:
      return "QUEUE_FULL";
  }
  return "UNKNOWN";
}

bool MissionManager::id_known(std::string_view id) const {
  if (active_ && active_->id == id) return true;
  for (const auto& q : queued_status_) {
    if (q.id == id) return true;
  }
  for (const auto& h : history_) {
    if (h.id == id) return true;
  }
  return false;
}

SubmitResult MissionManager::submit(Mission m, SteadyTime now) {
  if (m.id.empty() || m.id.size() > 64) return SubmitResult::kInvalidId;
  if (id_known(m.id)) return SubmitResult::kDuplicateId;  // ids are never reused
  if (m.waypoints.empty() || m.waypoints.size() > 64) return SubmitResult::kEmptyMission;
  for (const auto& w : m.waypoints) {
    if (!std::isfinite(w.pose.x) || !std::isfinite(w.pose.y) || !std::isfinite(w.pose.yaw) ||
        !std::isfinite(w.dwell_s) || w.dwell_s < 0.0 || w.dwell_s > cfg_.max_dwell_s) {
      return SubmitResult::kInvalidWaypoint;
    }
  }
  if (queued_.size() >= cfg_.queue_capacity) return SubmitResult::kQueueFull;
  MissionStatus st;
  st.id = m.id;
  st.waypoint_count = m.waypoints.size();
  st.submitted = now;
  queued_status_.push_back(st);
  queued_.push_back(std::move(m));
  emit(now, st, "submitted");
  return SubmitResult::kAccepted;
}

bool MissionManager::cancel(std::string_view id, SteadyTime now) {
  if (active_ && active_->id == id) {
    nav_.cancel();
    finish(now, MissionState::kCanceled, MissionError::kCanceled, "canceled while active");
    return true;
  }
  for (std::size_t i = 0; i < queued_.size(); ++i) {
    if (queued_[i].id == id) {
      MissionStatus st = queued_status_[i];
      st.state = MissionState::kCanceled;
      st.error = MissionError::kCanceled;
      st.finished = now;
      queued_.erase(queued_.begin() + static_cast<std::ptrdiff_t>(i));
      queued_status_.erase(queued_status_.begin() + static_cast<std::ptrdiff_t>(i));
      if (history_.size() >= cfg_.history_capacity) history_.pop_front();
      history_.push_back(st);
      emit(now, st, "canceled while queued");
      return true;
    }
  }
  return false;
}

void MissionManager::emit(SteadyTime now, const MissionStatus& s, std::string detail) {
  if (events_.size() >= 256) events_.erase(events_.begin());
  events_.push_back({now, s.id, s.state, s.error, s.waypoint_index, std::move(detail)});
}

void MissionManager::finish(SteadyTime now, MissionState st, MissionError err, std::string detail) {
  if (!active_) return;
  active_->state = st;
  active_->error = err;
  active_->finished = now;
  emit(now, *active_, std::move(detail));
  if (history_.size() >= cfg_.history_capacity) history_.pop_front();
  history_.push_back(*active_);
  active_.reset();
  active_mission_.reset();
}

void MissionManager::start_waypoint(SteadyTime now) {
  if (!active_ || !active_mission_) return;
  const auto& wp = active_mission_->waypoints[active_->waypoint_index];
  active_->state = MissionState::kNavigating;
  waypoint_started_ = now;
  nav_.start(wp.pose, now);
  emit(now, *active_, "navigating to " + wp.station);
}

Twist2D MissionManager::update(SteadyTime now, const Pose2D& pose, bool motion_authority,
                               bool localization_ok) {
  Twist2D cmd{};
  if (active_ && !motion_authority) {
    nav_.cancel();
    finish(now, MissionState::kFailed, MissionError::kSafetyAbort, "motion authority lost");
    return cmd;
  }
  if (!active_) {
    if (queued_.empty() || !motion_authority || !localization_ok) return cmd;
    active_mission_ = std::move(queued_.front());
    queued_.pop_front();
    active_ = queued_status_.front();
    queued_status_.pop_front();
    active_->started = now;
    start_waypoint(now);
  }
  if (!active_) return cmd;

  if (active_->state == MissionState::kDwelling) {
    if (now >= dwell_until_) {
      if (++active_->waypoint_index >= active_->waypoint_count) {
        finish(now, MissionState::kCompleted, MissionError::kNone, "all waypoints reached");
      } else {
        start_waypoint(now);
      }
    }
    return cmd;
  }

  // Navigating.
  if (now - waypoint_started_ > cfg_.waypoint_timeout) {
    nav_.cancel();
    finish(now, MissionState::kFailed, MissionError::kWaypointTimeout, "waypoint timeout");
    return cmd;
  }
  const NavStatus ns = nav_.update(now, pose, cmd);
  switch (ns) {
    case NavStatus::kRunning:
      return cmd;
    case NavStatus::kSucceeded: {
      const auto& wp = active_mission_->waypoints[active_->waypoint_index];
      active_->state = MissionState::kDwelling;
      dwell_until_ =
          now + std::chrono::duration_cast<Duration>(std::chrono::duration<double>(wp.dwell_s));
      emit(now, *active_, "arrived at " + wp.station);
      return {};
    }
    case NavStatus::kFailedNoPath:
      nav_.cancel();
      finish(now, MissionState::kFailed, MissionError::kNavigationNoPath, "no path");
      return {};
    case NavStatus::kFailedBlocked:
    case NavStatus::kIdle:
      if (active_->retries < cfg_.max_retries_per_waypoint) {
        ++active_->retries;
        emit(now, *active_, "retry " + std::to_string(active_->retries));
        start_waypoint(now);
        return {};
      }
      nav_.cancel();
      finish(now, MissionState::kFailed, MissionError::kNavigationBlocked, "retries exhausted");
      return {};
  }
  return {};
}

std::optional<MissionStatus> MissionManager::find(std::string_view id) const {
  if (active_ && active_->id == id) return active_;
  for (const auto& q : queued_status_) {
    if (q.id == id) return q;
  }
  for (const auto& h : history_) {
    if (h.id == id) return h;
  }
  return std::nullopt;
}

std::vector<MissionEvent> MissionManager::take_events() {
  std::vector<MissionEvent> out;
  out.swap(events_);
  return out;
}

}  // namespace rso::host
