// rso_safety_node: ROS 2 wrapper of the host safety supervisor, command arbiter and protective
// field (rso_host, the same code the host SIL runs). It is the ONLY publisher of the
// diff_drive_controller command (ADR 0003): Nav2 and teleop publish to their own topics and this
// node selects, limits and gates them.
//
//   /rso/cmd_vel/nav, /rso/cmd_vel/teleop (TwistStamped) --> arbiter -->
//   /diff_drive_controller/cmd_vel /rso/hw/status (FirmwareStatus), /scan, odometry     -->
//   supervisor --> /rso/hw/request (ARM, ...)
//   ~/arm ~/disarm ~/clear_faults ~/estop (Trigger), ~/authorize_teleop (SetBool)
//   /rso/safety/status (SafetyStatus)
//
// All timing uses std::chrono::steady_clock and message *receipt* time, never header stamps or
// ROS time, so a ROS clock jump cannot extend a timeout. Educational, not certified.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rs_interfaces/msg/firmware_status.hpp"
#include "rs_interfaces/msg/safety_status.hpp"
#include "rso_host/arbiter.hpp"
#include "rso_host/supervisor.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace {

namespace host = rso::host;
using geometry_msgs::msg::TwistStamped;
using rs_interfaces::msg::FirmwareStatus;
using rs_interfaces::msg::SafetyStatus;

host::SteadyTime steady_now() {
  return std::chrono::duration_cast<host::SteadyTime>(
      std::chrono::steady_clock::now().time_since_epoch());
}

host::Duration seconds(double s) {
  return std::chrono::duration_cast<host::Duration>(std::chrono::duration<double>(s));
}

bool fresh(const std::optional<host::SteadyTime>& rx, host::SteadyTime now, host::Duration max) {
  return rx && (now - *rx) <= max;
}

class SafetyNode : public rclcpp::Node {
 public:
  SafetyNode() : Node("rso_safety_node") {
    host::ArbiterConfig ac;
    ac.source_timeout = seconds(declare_parameter("source_timeout_s", 0.25));
    ac.max_linear_m_s = declare_parameter("max_linear_m_s", ac.max_linear_m_s);
    ac.max_angular_rad_s = declare_parameter("max_angular_rad_s", ac.max_angular_rad_s);
    ac.max_linear_accel_m_s2 = declare_parameter("max_linear_accel_m_s2", ac.max_linear_accel_m_s2);
    ac.max_angular_accel_rad_s2 =
        declare_parameter("max_angular_accel_rad_s2", ac.max_angular_accel_rad_s2);
    ac.max_wheel_rad_s = declare_parameter("max_wheel_rad_s", ac.max_wheel_rad_s);
    ac.geometry.wheel_radius_m = declare_parameter("wheel_radius_m", ac.geometry.wheel_radius_m);
    ac.geometry.track_width_m = declare_parameter("track_width_m", ac.geometry.track_width_m);
    arbiter_ = std::make_unique<host::CommandArbiter>(ac);

    field_cfg_.robot_radius_m =
        declare_parameter("field_robot_radius_m", field_cfg_.robot_radius_m);
    field_cfg_.stop_distance_m = declare_parameter("field_stop_m", field_cfg_.stop_distance_m);
    field_cfg_.slow_distance_m = declare_parameter("field_slow_m", field_cfg_.slow_distance_m);
    field_cfg_.half_angle_rad =
        declare_parameter("field_half_angle_rad", field_cfg_.half_angle_rad);
    field_cfg_.sensor_x_m = declare_parameter("field_sensor_x_m", field_cfg_.sensor_x_m);

    // Freshness limits are parameters: a best-effort 10 Hz scan in a loaded container needs more
    // margin than the deterministic host SIL.
    status_timeout_ = seconds(declare_parameter("status_timeout_s", 0.3));
    lidar_timeout_ = seconds(declare_parameter("lidar_timeout_s", 0.6));
    odom_timeout_ = seconds(declare_parameter("odom_timeout_s", 0.5));
    const double rate = declare_parameter("rate_hz", 50.0);

    cmd_pub_ = create_publisher<TwistStamped>("/diff_drive_controller/cmd_vel", 10);
    req_pub_ = create_publisher<std_msgs::msg::UInt8>("/rso/hw/request", 10);
    status_pub_ = create_publisher<SafetyStatus>("/rso/safety/status", 10);

    nav_sub_ = create_subscription<TwistStamped>(
        "/rso/cmd_vel/nav", 10,
        [this](const TwistStamped& m) { submit(host::CommandSource::kMission, m); });
    teleop_sub_ = create_subscription<TwistStamped>(
        "/rso/cmd_vel/teleop", 10,
        [this](const TwistStamped& m) { submit(host::CommandSource::kTeleop, m); });
    fw_sub_ =
        create_subscription<FirmwareStatus>("/rso/hw/status", 10, [this](const FirmwareStatus& m) {
          fw_ = m;
          fw_rx_ = steady_now();
        });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::LaserScan& m) {
          scan_ = m;
          scan_rx_ = steady_now();
        });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/diff_drive_controller/odom", 10,
        [this](const nav_msgs::msg::Odometry&) { odom_rx_ = steady_now(); });

    // Operator requests only set a one-shot flag; the supervisor acts on the next cycle and the
    // outcome is observable on /rso/safety/status (no blocking inside a service callback).
    auto trigger = [this](const char* name, bool host::OperatorRequest::* flag) {
      return create_service<std_srvs::srv::Trigger>(
          std::string("~/") + name,
          [this, flag, name](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                             std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
            pending_.*flag = true;
            res->success = true;
            res->message = std::string(name) + " requested; see /rso/safety/status";
            RCLCPP_INFO(get_logger(), "operator request: %s", name);
          });
    };
    srv_arm_ = trigger("arm", &host::OperatorRequest::arm);
    srv_disarm_ = trigger("disarm", &host::OperatorRequest::disarm);
    srv_clear_ = trigger("clear_faults", &host::OperatorRequest::clear);
    srv_estop_ = trigger("estop", &host::OperatorRequest::estop);
    srv_teleop_ = create_service<std_srvs::srv::SetBool>(
        "~/authorize_teleop", [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
                                     std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
          teleop_authorized_ = req->data;
          arbiter_->set_teleop_authorized(req->data);
          res->success = true;
        });

    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { cycle(); });
  }

 private:
  void submit(host::CommandSource src, const TwistStamped& m) {
    const host::Twist2D t{m.twist.linear.x, m.twist.angular.z};
    if (arbiter_->submit(src, t, steady_now())) last_request_v_ = t.v;
  }

  void cycle() {
    const auto now = steady_now();
    const bool st_fresh = fw_ && fresh(fw_rx_, now, status_timeout_);
    host::SupervisorInputs in;
    in.link_connected = st_fresh && fw_->link_state == FirmwareStatus::LINK_CONNECTED;
    in.version_mismatch = fw_ && fw_->link_state == FirmwareStatus::LINK_VERSION_MISMATCH;
    in.telemetry_fresh = st_fresh && fw_->telemetry_fresh;
    in.fw_state = (fw_ && fw_->fw_state != 255) ? fw_->fw_state : 0;
    in.fw_faults = fw_ ? fw_->fw_faults : 0u;
    in.lidar_fresh = fresh(scan_rx_, now, lidar_timeout_);
    in.odometry_fresh = fresh(odom_rx_, now, odom_timeout_);
    in.localization_ok = true;  // localization health gates missions in rso_mission_node
    in.protective_scale = field_.scale;
    const host::OperatorRequest op = pending_;
    pending_ = {};
    const auto out = supervisor_.update(now, in, op);
    for (const auto req : out.transport_requests) {
      std_msgs::msg::UInt8 m;
      m.data = static_cast<std::uint8_t>(req);
      req_pub_->publish(m);
    }

    field_ = {};
    if (scan_ && in.lidar_fresh) {
      const host::ScanView view{scan_->ranges.data(),   scan_->ranges.size(), scan_->angle_min,
                                scan_->angle_increment, scan_->range_min,     scan_->range_max};
      const double dir = last_request_v_ > 0.0 ? 1.0 : (last_request_v_ < 0.0 ? -1.0 : 0.0);
      field_ = host::evaluate_protective_field(field_cfg_, view, dir);
    }
    const double scale = std::min(out.velocity_scale, field_.scale);
    const host::Inhibits inh{out.estop_inhibit, out.fault_inhibit, out.motion_authority, scale};
    const auto arb = arbiter_->update(now, inh);

    // Every cycle, zeros included: the controller's cmd_vel_timeout must never be what stops us.
    TwistStamped cmd;
    cmd.header.stamp = this->now();
    cmd.header.frame_id = "base_link";
    cmd.twist.linear.x = arb.twist.v;
    cmd.twist.angular.z = arb.twist.w;
    cmd_pub_->publish(cmd);

    if (supervisor_.state() != last_state_) {
      RCLCPP_INFO(get_logger(), "supervisor %s -> %s",
                  std::string(host::to_string(last_state_)).c_str(),
                  std::string(host::to_string(supervisor_.state())).c_str());
      last_state_ = supervisor_.state();
    }
    if (++cycles_ % 5 == 0) publish_status(out, arb, scale);
  }

  void publish_status(const host::SupervisorOutputs& out, const host::ArbiterOutput& arb,
                      double scale) {
    SafetyStatus s;
    s.stamp = now();
    s.state = std::string(host::to_string(supervisor_.state()));
    s.fault_mask = supervisor_.fault_mask();
    for (std::size_t i = 0; i < host::kNumHostFaults; ++i) {
      const auto f = static_cast<host::HostFault>(i);
      if (supervisor_.has(f)) s.faults.emplace_back(host::to_string(f));
    }
    s.motion_authority = out.motion_authority;
    s.velocity_scale = scale;
    s.protective_scale = field_.scale;
    s.min_clearance_m = field_.min_clearance_m;
    s.inhibit = static_cast<std::uint8_t>(arb.inhibit);
    s.selected_source = !arb.selected                                   ? ""
                        : *arb.selected == host::CommandSource::kTeleop ? "teleop"
                                                                        : "mission";
    s.teleop_authorized = teleop_authorized_;
    s.last_refusal = std::string(supervisor_.last_refusal());
    status_pub_->publish(s);
  }

  std::unique_ptr<host::CommandArbiter> arbiter_;
  host::SafetySupervisor supervisor_{};
  host::ProtectiveFieldConfig field_cfg_{};
  host::FieldResult field_{};
  host::OperatorRequest pending_{};
  host::SupervisorState last_state_{host::SupervisorState::kBoot};
  bool teleop_authorized_{false};
  double last_request_v_{0.0};
  std::uint64_t cycles_{0};
  host::Duration status_timeout_{}, lidar_timeout_{}, odom_timeout_{};

  std::optional<FirmwareStatus> fw_;
  std::optional<sensor_msgs::msg::LaserScan> scan_;
  std::optional<host::SteadyTime> fw_rx_, scan_rx_, odom_rx_;

  rclcpp::Publisher<TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr req_pub_;
  rclcpp::Publisher<SafetyStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<TwistStamped>::SharedPtr nav_sub_, teleop_sub_;
  rclcpp::Subscription<FirmwareStatus>::SharedPtr fw_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_arm_, srv_disarm_, srv_clear_, srv_estop_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr srv_teleop_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SafetyNode>());
  rclcpp::shutdown();
  return 0;
}
