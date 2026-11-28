#include "rs_hardware/sil_system.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <functional>
#include <limits>
#include <numbers>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rso_host/kinematics.hpp"

namespace rs_hardware {

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace {
std::uint32_t hal_now(void* c) {
  auto* h = static_cast<RsoSilSystem::Hal*>(c);
  return static_cast<std::uint32_t>(static_cast<std::uint64_t>(h->t_us));
}
std::uint16_t hal_encoder(void* c, std::uint8_t w) {
  auto* h = static_cast<RsoSilSystem::Hal*>(c);
  return w == 0 ? h->plant->left().encoder_raw() : h->plant->right().encoder_raw();
}
void hal_motor(void* c, std::uint8_t w, float d) {
  auto* h = static_cast<RsoSilSystem::Hal*>(c);
  if (w < 2) h->duty[w] = std::isfinite(d) ? std::clamp(static_cast<double>(d), -1.0, 1.0) : 0.0;
}
void hal_enable(void* c, bool e) { static_cast<RsoSilSystem::Hal*>(c)->enabled = e; }
std::size_t hal_tx(void* c, const std::uint8_t* d, std::size_t n) {
  auto* h = static_cast<RsoSilSystem::Hal*>(c);
  h->f2h->write(std::span<const std::uint8_t>(d, n), h->now_s);
  return n;
}
std::int32_t wrap_diff(std::int32_t now, std::int32_t before) {
  const std::uint32_t d = static_cast<std::uint32_t>(now) - static_cast<std::uint32_t>(before);
  return d <= 0x7FFFFFFFu ? static_cast<std::int32_t>(d) : -static_cast<std::int32_t>(~d) - 1;
}
}  // namespace

RsoSilSystem::RsoSilSystem() = default;
RsoSilSystem::~RsoSilSystem() = default;

CallbackReturn RsoSilSystem::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) {
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto& hp = info_.hardware_parameters;
  auto param = [&](const std::string& k, const std::string& def) {
    const auto it = hp.find(k);
    return it == hp.end() ? def : it->second;
  };
  if (info_.joints.size() != 2) {
    RCLCPP_ERROR(get_logger(), "expected exactly 2 wheel joints, got %zu", info_.joints.size());
    return CallbackReturn::ERROR;
  }
  for (const auto& j : info_.joints) {
    const bool vel_cmd = j.command_interfaces.size() == 1 &&
                         j.command_interfaces[0].name == hardware_interface::HW_IF_VELOCITY;
    if (!vel_cmd || j.state_interfaces.size() != 2) {
      RCLCPP_ERROR(get_logger(), "joint %s: need 1 velocity command + position/velocity states",
                   j.name.c_str());
      return CallbackReturn::ERROR;
    }
  }
  joint_[0] = param("left_joint", "left_wheel_joint");
  joint_[1] = param("right_joint", "right_wheel_joint");
  {
    // xacro renders boolean-looking values as Python literals ("False"), so compare loosely.
    std::string v = param("auto_arm", "true");
    std::transform(v.begin(), v.end(), v.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    auto_arm_ = !(v == "false" || v == "0" || v == "no");
  }
  try {
    cfg_ = rso::sim::load_scenario(param("scenario_file", ""));
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(), "scenario: %s", e.what());
    return CallbackReturn::ERROR;
  }
  cfg_.seed = static_cast<std::uint64_t>(std::stoull(param("seed", std::to_string(cfg_.seed))));
  rad_per_tick_ = 2.0 * std::numbers::pi / cfg_.plant.motor.counts_per_rev;

  plant_ = std::make_unique<rso::sim::RobotPlant>(cfg_.plant, cfg_.start);
  h2f_ = std::make_unique<rso::sim::FaultyLink>(cfg_.seed ^ 0x5555);
  f2h_ = std::make_unique<rso::sim::FaultyLink>(cfg_.seed ^ 0x6666);
  plant_rng_ = std::make_unique<rso::sim::Prng>(cfg_.seed ^ 0x1111);
  sensor_rng_ = std::make_unique<rso::sim::Prng>(cfg_.seed ^ 0x2222);
  hal_ctx_.plant = plant_.get();
  hal_ctx_.f2h = f2h_.get();
  hal_.ctx = &hal_ctx_;
  hal_.now_us = hal_now;
  hal_.encoder_raw = hal_encoder;
  hal_.motor_set = hal_motor;
  hal_.motor_enable = hal_enable;
  hal_.tx_write = hal_tx;
  rso_fw_config_t fwc;
  rso_fw_default_config(&fwc);
  fwc.boot_id = static_cast<std::uint32_t>(cfg_.seed * 2654435761u);
  max_wheel_rad_s_ = fwc.max_wheel_mrad_s / 1000.0;
  fw_ = std::make_unique<rso_fw_t>();
  if (!rso_fw_init(fw_.get(), &hal_, &fwc)) return CallbackReturn::ERROR;
  sink_.link = h2f_.get();
  sink_.now_s = &sim_s_;
  rso::host::TransportConfig tc;
  tc.nonce_seed = static_cast<std::uint32_t>(cfg_.seed | 1u);
  client_ = std::make_unique<rso::host::TransportClient>(sink_, tc);

  if (auto exec = params.executor.lock()) {
    node_ = std::make_shared<rclcpp::Node>("rso_sil_sensors");
    exec->add_node(node_);
  } else {
    RCLCPP_WARN(get_logger(), "no executor: sensor topics disabled");
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn RsoSilSystem::on_configure(const rclcpp_lifecycle::State&) {
  if (node_ && !scan_pub_) {
    scan_pub_ =
        node_->create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
    imu_pub_ = node_->create_publisher<sensor_msgs::msg::Imu>("imu/data", rclcpp::SensorDataQoS());
    truth_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("sim/ground_truth", 10);
    diag_pub_ = node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics", 10);
    fault_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "sim/fault/link_disconnect", 10,
        [this](const std_msgs::msg::Bool& m) { link_cut_.store(m.data); });
    status_pub_ = node_->create_publisher<rs_interfaces::msg::FirmwareStatus>("rso/hw/status", 10);
    request_sub_ = node_->create_subscription<std_msgs::msg::UInt8>(
        "rso/hw/request", 10, [this](const std_msgs::msg::UInt8& m) {
          const auto t = m.data;
          if (t != RSO_MSG_ARM && t != RSO_MSG_DISARM && t != RSO_MSG_CLEAR_FAULTS &&
              t != RSO_MSG_ESTOP) {
            RCLCPP_WARN(get_logger(), "ignoring request type 0x%02x", t);
            return;
          }
          const std::lock_guard<std::mutex> lock(request_mu_);
          if (requests_.size() < 16) requests_.push_back(t);
        });
  }
  for (const auto& j : info_.joints) {
    set_state(j.name + "/" + hardware_interface::HW_IF_POSITION, 0.0);
    set_state(j.name + "/" + hardware_interface::HW_IF_VELOCITY, 0.0);
  }
  client_->connect(rso::host::SteadyTime{std::chrono::microseconds(sim_us_)});
  if (!step_until(2.0,
                  [this] { return client_->status().state == rso::host::LinkState::kConnected; })) {
    RCLCPP_ERROR(get_logger(), "firmware handshake failed");
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn RsoSilSystem::on_activate(const rclcpp_lifecycle::State&) {
  if (!auto_arm_) {
    RCLCPP_INFO(get_logger(), "active, firmware DISARMED: the host supervisor grants authority");
    return CallbackReturn::SUCCESS;
  }
  // Activation = explicit ARM of the firmware (motion authority). It fails closed.
  client_->request(RSO_MSG_ARM, rso::host::SteadyTime{std::chrono::microseconds(sim_us_)});
  if (!step_until(1.0, [this] { return fw_state_reported() == RSO_FW_ACTIVE; })) {
    RCLCPP_ERROR(get_logger(), "firmware refused ARM (state %u, faults 0x%x)",
                 static_cast<unsigned>(fw_state_reported()), fw_->fault_flags);
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(get_logger(), "firmware ACTIVE (session 0x%08x)", client_->status().session_id);
  return CallbackReturn::SUCCESS;
}

CallbackReturn RsoSilSystem::on_deactivate(const rclcpp_lifecycle::State&) {
  // Deactivation revokes motor authority: DISARM and wait for the controlled stop to finish.
  client_->request(RSO_MSG_DISARM, rso::host::SteadyTime{std::chrono::microseconds(sim_us_)});
  const bool ok = step_until(2.5, [this] {
    const auto s = fw_state_reported();
    return s == RSO_FW_DISARMED || s == RSO_FW_FAULT_LATCHED || s == RSO_FW_ESTOP;
  });
  RCLCPP_INFO(get_logger(), "firmware %s after deactivate", rso_fw_state_name(fw_->state));
  return ok ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

std::uint8_t RsoSilSystem::fw_state_reported() const {
  const auto& t = client_->status().telemetry;
  return t ? t->state : 0xFF;
}

bool RsoSilSystem::step_until(double max_seconds, const std::function<bool()>& done) {
  for (double t = 0.0; t < max_seconds; t += 0.02) {
    step_sim(0.02);
    if (done()) return true;
  }
  return false;
}

void RsoSilSystem::step_sim(double seconds) {
  const int steps = std::clamp(static_cast<int>(std::lround(seconds * 1000.0)), 0, 100);
  const bool cut = link_cut_.load();
  h2f_->faults().connected = !cut;
  f2h_->faults().connected = !cut;
  for (int i = 0; i < steps; ++i) {
    sim_us_ += 1000;
    sim_s_ = static_cast<double>(sim_us_) * 1e-6;
    hal_ctx_.t_us = sim_us_;
    hal_ctx_.now_s = sim_s_;
    const auto now = rso::host::SteadyTime{std::chrono::microseconds(sim_us_)};
    if (sim_us_ % 5000 == 0) {
      h2f_->deliver(sim_s_, [&](std::span<const std::uint8_t> b) {
        rso_fw_rx(fw_.get(), b.data(), b.size());
      });
      rso_fw_step(fw_.get());
    }
    plant_->step(hal_ctx_.enabled ? hal_ctx_.duty[0] : 0.0,
                 hal_ctx_.enabled ? hal_ctx_.duty[1] : 0.0, hal_ctx_.enabled, 0.001, *plant_rng_,
                 cfg_.world);
    f2h_->deliver(sim_s_, [&](std::span<const std::uint8_t> b) { client_->on_bytes(b, now); });
    if (sim_us_ % 20000 == 0) client_->tick(now);
  }
  const auto& st = client_->status();
  if (st.telemetry && st.telemetry_received != last_telemetry_rx_) {
    last_telemetry_rx_ = st.telemetry_received;
    const std::int32_t ticks[2] = {st.telemetry->left_pos_ticks, st.telemetry->right_pos_ticks};
    const std::int32_t vel[2] = {st.telemetry->left_vel_mrad_s, st.telemetry->right_vel_mrad_s};
    for (int w = 0; w < 2; ++w) {
      if (last_ticks_[w]) pos_rad_[w] += wrap_diff(ticks[w], *last_ticks_[w]) * rad_per_tick_;
      last_ticks_[w] = ticks[w];
      vel_rad_s_[w] = vel[w] / 1000.0;
    }
  }
}

void RsoSilSystem::apply_requests() {
  std::deque<std::uint8_t> pending;
  {
    const std::lock_guard<std::mutex> lock(request_mu_);
    pending.swap(requests_);
  }
  for (const auto t : pending) {
    const auto seq = client_->request(static_cast<rso_msg_type_t>(t),
                                      rso::host::SteadyTime{std::chrono::microseconds(sim_us_)});
    RCLCPP_INFO(get_logger(), "supervisor request 0x%02x %s", t, seq ? "sent" : "NOT sent");
  }
}

return_type RsoSilSystem::read(const rclcpp::Time&, const rclcpp::Duration& period) {
  apply_requests();
  step_sim(std::min(period.seconds(), 0.1));
  set_state(joint_[0] + "/" + hardware_interface::HW_IF_POSITION, pos_rad_[0]);
  set_state(joint_[0] + "/" + hardware_interface::HW_IF_VELOCITY, vel_rad_s_[0]);
  set_state(joint_[1] + "/" + hardware_interface::HW_IF_POSITION, pos_rad_[1]);
  set_state(joint_[1] + "/" + hardware_interface::HW_IF_VELOCITY, vel_rad_s_[1]);
  publish_sensors();
  return return_type::OK;
}

return_type RsoSilSystem::write(const rclcpp::Time&, const rclcpp::Duration&) {
  double cmd[2];
  for (int w = 0; w < 2; ++w) {
    const double c = get_command<double>(joint_[w] + "/" + hardware_interface::HW_IF_VELOCITY);
    cmd[w] = std::isfinite(c) ? c : 0.0;  // unset (NaN) or invalid commands become zero
  }
  // Defence in depth: curvature-preserving wheel limit before the firmware's own rejection.
  const auto lim = rso::host::limit_wheel_speeds({cmd[0], cmd[1]}, max_wheel_rad_s_);
  if (client_->status().state == rso::host::LinkState::kConnected &&
      fw_state_reported() == RSO_FW_ACTIVE) {
    client_->send_wheel_speeds(lim, rso::host::SteadyTime{std::chrono::microseconds(sim_us_)});
  }
  return return_type::OK;
}

void RsoSilSystem::publish_sensors() {
  if (!node_) return;
  const auto stamp = node_->now();
  const auto& tr = plant_->truth();
  if (sim_s_ >= next_scan_s_) {
    next_scan_s_ = sim_s_ + 1.0 / cfg_.plant.lidar.rate_hz;
    const auto s = plant_->scan(cfg_.world, sim_s_, *sensor_rng_);
    sensor_msgs::msg::LaserScan m;
    m.header.stamp = stamp;
    m.header.frame_id = "laser_link";
    m.angle_min = static_cast<float>(s.angle_min);
    m.angle_increment = static_cast<float>(s.angle_increment);
    m.angle_max = static_cast<float>(s.angle_min + s.angle_increment * (s.ranges.size() - 1));
    m.range_min = static_cast<float>(s.range_min);
    m.range_max = static_cast<float>(s.range_max);
    m.scan_time = static_cast<float>(1.0 / cfg_.plant.lidar.rate_hz);
    m.ranges = s.ranges;
    scan_pub_->publish(m);
    nav_msgs::msg::Odometry o;  // evaluation only: never consumed by the control stack
    o.header.stamp = stamp;
    o.header.frame_id = "sim_world";
    o.child_frame_id = "base_link";
    o.pose.pose.position.x = tr.x;
    o.pose.pose.position.y = tr.y;
    o.pose.pose.orientation.z = std::sin(tr.yaw / 2.0);
    o.pose.pose.orientation.w = std::cos(tr.yaw / 2.0);
    o.twist.twist.linear.x = tr.v;
    o.twist.twist.angular.z = tr.w;
    truth_pub_->publish(o);
  }
  if (sim_s_ >= next_imu_s_) {
    next_imu_s_ = sim_s_ + 0.02;
    sensor_msgs::msg::Imu m;
    m.header.stamp = stamp;
    m.header.frame_id = "imu_link";
    m.orientation_covariance[0] = -1.0;  // no orientation estimate
    m.angular_velocity.z = plant_->gyro_z(*sensor_rng_);
    m.angular_velocity_covariance[0] = m.angular_velocity_covariance[4] = 1e-3;
    m.angular_velocity_covariance[8] = 4e-6;
    m.linear_acceleration_covariance[0] = -1.0;
    imu_pub_->publish(m);
  }
  if (status_pub_) {
    const auto& st = client_->status();
    rs_interfaces::msg::FirmwareStatus fs;
    fs.stamp = stamp;
    fs.link_state = static_cast<std::uint8_t>(st.state);
    fs.telemetry_fresh = st.telemetry_fresh;
    fs.fw_state = fw_state_reported();
    fs.fw_faults = st.telemetry ? st.telemetry->fault_flags : 0u;
    fs.session_id = st.session_id;
    fs.link_losses = st.counters.link_losses;
    status_pub_->publish(fs);
  }
  if (sim_s_ >= next_diag_s_) {
    next_diag_s_ = sim_s_ + 0.5;
    const auto& st = client_->status();
    diagnostic_msgs::msg::DiagnosticArray a;
    a.header.stamp = stamp;
    diagnostic_msgs::msg::DiagnosticStatus d;
    d.name = "rso: firmware";
    d.hardware_id = "rso_sil";
    const auto s = fw_state_reported();
    if (!st.telemetry_fresh) {
      d.level = diagnostic_msgs::msg::DiagnosticStatus::STALE;
      d.message = "no fresh telemetry";
    } else if (s == RSO_FW_FAULT_LATCHED || s == RSO_FW_ESTOP) {
      d.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      d.message = rso_fw_state_name(static_cast<rso_fw_state_t>(s));
    } else {
      d.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      d.message = rso_fw_state_name(static_cast<rso_fw_state_t>(s));
    }
    auto kv = [&](const char* k, const std::string& v) {
      diagnostic_msgs::msg::KeyValue x;
      x.key = k;
      x.value = v;
      d.values.push_back(x);
    };
    kv("state", rso_fw_state_name(static_cast<rso_fw_state_t>(s)));
    kv("fault_flags", std::to_string(st.telemetry ? st.telemetry->fault_flags : 0u));
    kv("link_state", std::to_string(static_cast<int>(st.state)));
    kv("session", std::to_string(st.session_id));
    kv("link_losses", std::to_string(st.counters.link_losses));
    a.status.push_back(d);
    diag_pub_->publish(a);
  }
}

}  // namespace rs_hardware

PLUGINLIB_EXPORT_CLASS(rs_hardware::RsoSilSystem, hardware_interface::SystemInterface)
