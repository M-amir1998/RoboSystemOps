// rso_mission_node: ROS 2 wrapper of rso::host::MissionManager (the same mission logic the host
// SIL runs) with a Navigator backed by Nav2 NavigateToPose.
//
//   action  /rso/execute_mission (rs_interfaces/ExecuteMission)
//   input   /rso/safety/status (motion authority), TF map -> base_link (localization health)
//   output  Nav2 goals; Nav2's velocity goes to the safety node, never straight to the wheels.
//
// Policies come from MissionManager: a mission starts only with motion authority and healthy
// localization, losing authority aborts it (SAFETY_ABORT) and cancels the Nav2 goal, nothing
// resumes on its own. Single-threaded executor: all callbacks and the timer are serialized.
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rs_interfaces/action/execute_mission.hpp"
#include "rs_interfaces/msg/safety_status.hpp"
#include "rso_host/mission.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace {

namespace host = rso::host;
using Execute = rs_interfaces::action::ExecuteMission;
using ExecuteHandle = rclcpp_action::ServerGoalHandle<Execute>;
using Nav = nav2_msgs::action::NavigateToPose;
using NavHandle = rclcpp_action::ClientGoalHandle<Nav>;

host::SteadyTime steady_now() {
  return std::chrono::duration_cast<host::SteadyTime>(
      std::chrono::steady_clock::now().time_since_epoch());
}

/// Navigator over Nav2. Every start() opens a new generation; responses and results from an
/// older generation are ignored, and a goal accepted after it was superseded or cancelled is
/// cancelled at once, so no stale Nav2 goal keeps driving.
class Nav2Navigator : public host::Navigator {
 public:
  explicit Nav2Navigator(rclcpp::Node& node)
      : node_(node), client_(rclcpp_action::create_client<Nav>(&node, "navigate_to_pose")) {}

  void start(const host::Pose2D& g, host::SteadyTime) override {
    cancel();
    const auto gen = ++gen_;
    if (!client_->action_server_is_ready()) {
      RCLCPP_WARN(node_.get_logger(), "navigate_to_pose server not available");
      status_ = host::NavStatus::kFailedBlocked;
      return;
    }
    status_ = host::NavStatus::kRunning;
    Nav::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = node_.now();
    goal.pose.pose.position.x = g.x;
    goal.pose.pose.position.y = g.y;
    goal.pose.pose.orientation.z = std::sin(g.yaw / 2.0);
    goal.pose.pose.orientation.w = std::cos(g.yaw / 2.0);
    rclcpp_action::Client<Nav>::SendGoalOptions opt;
    opt.goal_response_callback = [this, gen](const NavHandle::SharedPtr& h) {
      if (gen != gen_) {
        if (h) client_->async_cancel_goal(h);
        return;
      }
      if (!h) {
        RCLCPP_WARN(node_.get_logger(), "Nav2 rejected the goal");
        status_ = host::NavStatus::kFailedBlocked;
        return;
      }
      handle_ = h;
    };
    opt.result_callback = [this, gen](const NavHandle::WrappedResult& r) {
      if (gen != gen_) return;
      handle_.reset();
      if (r.code == rclcpp_action::ResultCode::SUCCEEDED) {
        status_ = host::NavStatus::kSucceeded;
        return;
      }
      // Nav2 forwards the planner (2xx) or controller (1xx) error code of the failing server.
      const auto code = r.result ? r.result->error_code : 0;
      status_ = (code >= 200 && code < 300) ? host::NavStatus::kFailedNoPath
                                            : host::NavStatus::kFailedBlocked;
      RCLCPP_WARN(node_.get_logger(), "Nav2 goal ended with result %d, error code %u",
                  static_cast<int>(r.code), static_cast<unsigned>(code));
    };
    client_->async_send_goal(goal, opt);
  }

  host::NavStatus update(host::SteadyTime, const host::Pose2D&, host::Twist2D& cmd) override {
    cmd = {};  // Nav2 publishes the velocity itself (to the safety node)
    return status_;
  }

  void cancel() override {
    ++gen_;
    if (handle_) client_->async_cancel_goal(handle_);
    handle_.reset();
    status_ = host::NavStatus::kIdle;
  }

  [[nodiscard]] bool goal_active() const { return handle_ != nullptr; }

 private:
  rclcpp::Node& node_;
  rclcpp_action::Client<Nav>::SharedPtr client_;
  NavHandle::SharedPtr handle_;
  std::uint64_t gen_{0};
  host::NavStatus status_{host::NavStatus::kIdle};
};

class MissionNode : public rclcpp::Node {
 public:
  MissionNode() : Node("rso_mission_node"), nav_(*this), tf_buffer_(get_clock()), tf_(tf_buffer_) {
    const auto names = declare_parameter("station_names", std::vector<std::string>{});
    const auto xs = declare_parameter("station_x", std::vector<double>{});
    const auto ys = declare_parameter("station_y", std::vector<double>{});
    const auto yaws = declare_parameter("station_yaw", std::vector<double>{});
    if (names.size() != xs.size() || names.size() != ys.size() || names.size() != yaws.size()) {
      throw std::runtime_error("station_* parameter arrays differ in length");
    }
    for (std::size_t i = 0; i < names.size(); ++i) stations_[names[i]] = {xs[i], ys[i], yaws[i]};
    authority_timeout_ = std::chrono::duration_cast<host::Duration>(
        std::chrono::duration<double>(declare_parameter("authority_timeout_s", 0.5)));
    pose_timeout_s_ = declare_parameter("pose_timeout_s", 1.0);
    host::MissionConfig mc;
    mc.max_retries_per_waypoint =
        static_cast<std::uint32_t>(declare_parameter("max_retries_per_waypoint", 1));
    mc.waypoint_timeout = std::chrono::duration_cast<host::Duration>(
        std::chrono::duration<double>(declare_parameter("waypoint_timeout_s", 120.0)));
    manager_ = std::make_unique<host::MissionManager>(nav_, mc);

    safety_sub_ = create_subscription<rs_interfaces::msg::SafetyStatus>(
        "/rso/safety/status", 10, [this](const rs_interfaces::msg::SafetyStatus& m) {
          authority_ = m.motion_authority;
          authority_rx_ = steady_now();
        });
    server_ = rclcpp_action::create_server<Execute>(
        this, "/rso/execute_mission",
        [](const rclcpp_action::GoalUUID&, std::shared_ptr<const Execute::Goal>) {
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<ExecuteHandle> h) { return on_cancel(h); },
        [this](const std::shared_ptr<ExecuteHandle> h) { on_accepted(h); });
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { tick(); });
    RCLCPP_INFO(get_logger(), "%zu stations", stations_.size());
  }

 private:
  void finish_rejected(const std::shared_ptr<ExecuteHandle>& h, const std::string& why) {
    auto r = std::make_shared<Execute::Result>();
    r->state = "REJECTED";
    r->error = why;
    h->abort(r);
    RCLCPP_WARN(get_logger(), "mission '%s' rejected: %s", h->get_goal()->mission_id.c_str(),
                why.c_str());
  }

  void on_accepted(const std::shared_ptr<ExecuteHandle>& h) {
    const auto& g = *h->get_goal();
    host::Mission m;
    m.id = g.mission_id;
    for (const auto& name : g.stations) {
      const auto it = stations_.find(name);
      if (it == stations_.end()) return finish_rejected(h, "UNKNOWN_STATION " + name);
      m.waypoints.push_back({name, it->second, g.dwell_s});
    }
    const auto res = manager_->submit(std::move(m), steady_now());
    if (res != host::SubmitResult::kAccepted) {
      return finish_rejected(h, std::string(host::to_string(res)));
    }
    goals_[g.mission_id] = h;
    RCLCPP_INFO(get_logger(), "mission '%s' accepted (%zu stations)", g.mission_id.c_str(),
                g.stations.size());
  }

  rclcpp_action::CancelResponse on_cancel(const std::shared_ptr<ExecuteHandle>& h) {
    return manager_->cancel(h->get_goal()->mission_id, steady_now())
               ? rclcpp_action::CancelResponse::ACCEPT
               : rclcpp_action::CancelResponse::REJECT;
  }

  std::optional<host::Pose2D> pose() {
    try {
      const auto t = tf_buffer_.lookupTransform("map", "base_link", tf2::TimePointZero);
      const double age = (now() - rclcpp::Time(t.header.stamp, RCL_ROS_TIME)).seconds();
      if (age > pose_timeout_s_) return std::nullopt;
      const auto& q = t.transform.rotation;
      const double yaw =
          std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      return host::Pose2D{t.transform.translation.x, t.transform.translation.y, yaw};
    } catch (const tf2::TransformException&) {
      return std::nullopt;
    }
  }

  void tick() {
    const auto now_s = steady_now();
    const auto p = pose();
    const bool authority =
        authority_ && authority_rx_ && (now_s - *authority_rx_) <= authority_timeout_;
    manager_->update(now_s, p.value_or(host::Pose2D{}), authority, p.has_value());
    for (const auto& e : manager_->take_events()) {
      RCLCPP_INFO(get_logger(), "mission %s: %s %s wp=%zu %s", e.id.c_str(),
                  std::string(host::to_string(e.state)).c_str(),
                  std::string(host::to_string(e.error)).c_str(), e.waypoint_index,
                  e.detail.c_str());
      const auto it = goals_.find(e.id);
      if (it == goals_.end() || !it->second->is_active()) continue;
      const auto st = manager_->find(e.id);
      auto fb = std::make_shared<Execute::Feedback>();
      fb->state = std::string(host::to_string(e.state));
      fb->waypoint_index = static_cast<std::uint32_t>(e.waypoint_index);
      fb->waypoint_count = st ? static_cast<std::uint32_t>(st->waypoint_count) : 0u;
      const auto& stations = it->second->get_goal()->stations;
      if (e.waypoint_index < stations.size()) fb->station = stations[e.waypoint_index];
      it->second->publish_feedback(fb);
    }
    for (auto it = goals_.begin(); it != goals_.end();) {
      const auto st = manager_->find(it->first);
      const bool done = st && (st->state == host::MissionState::kCompleted ||
                               st->state == host::MissionState::kCanceled ||
                               st->state == host::MissionState::kFailed);
      if (!done) {
        ++it;
        continue;
      }
      auto r = std::make_shared<Execute::Result>();
      r->state = std::string(host::to_string(st->state));
      r->error = std::string(host::to_string(st->error));
      r->waypoints_reached = static_cast<std::uint32_t>(
          st->state == host::MissionState::kCompleted ? st->waypoint_count : st->waypoint_index);
      auto& h = it->second;
      if (h->is_active()) {
        if (st->state == host::MissionState::kCompleted) {
          h->succeed(r);
        } else if (st->state == host::MissionState::kCanceled && h->is_canceling()) {
          h->canceled(r);
        } else {
          h->abort(r);
        }
      }
      it = goals_.erase(it);
    }
  }

  Nav2Navigator nav_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_;
  std::unique_ptr<host::MissionManager> manager_;
  std::map<std::string, host::Pose2D> stations_;
  std::map<std::string, std::shared_ptr<ExecuteHandle>> goals_;
  bool authority_{false};
  std::optional<host::SteadyTime> authority_rx_;
  host::Duration authority_timeout_{};
  double pose_timeout_s_{1.0};
  rclcpp::Subscription<rs_interfaces::msg::SafetyStatus>::SharedPtr safety_sub_;
  rclcpp_action::Server<Execute>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionNode>());
  rclcpp::shutdown();
  return 0;
}
