// ros2_control SystemInterface for the closed-loop SIL backend (ROS 2 Jazzy, ros2_control 4.x).
//
// Command path (identical to the real robot except for the byte link):
//   diff_drive_controller -> this SystemInterface::write() -> rso::host::TransportClient
//   -> wire protocol frames -> in-memory faulty link -> REAL firmware core (rso_fw_t)
//   -> SIL HAL -> deterministic wheel/body plant. Telemetry flows back the same way.
//
// The plugin also publishes simulated sensors (/scan, /imu/data), evaluation-only ground truth
// (/sim/ground_truth) and firmware diagnostics (/diagnostics) from a node it adds to the
// controller manager's executor. /sim/fault/link_disconnect (std_msgs/Bool) cuts the link to
// inject faults. Fidelity limits: docs/architecture/sil_fidelity.md.
#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "rso_fw/firmware.h"
#include "rso_host/transport_client.hpp"
#include "rso_sim/faulty_link.hpp"
#include "rso_sim/sil.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"

namespace rs_hardware {

class RsoSilSystem : public hardware_interface::SystemInterface {
 public:
  RsoSilSystem();
  ~RsoSilSystem() override;

  hardware_interface::CallbackReturn on_init(
      const hardware_interface::HardwareComponentInterfaceParams& params) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& prev) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& prev) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& prev) override;
  hardware_interface::return_type read(const rclcpp::Time& time,
                                       const rclcpp::Duration& period) override;
  hardware_interface::return_type write(const rclcpp::Time& time,
                                        const rclcpp::Duration& period) override;

  // Byte sink from the transport client into the host->MCU link (public for the HAL glue).
  struct Sink : rso::host::ByteSink {
    rso::sim::FaultyLink* link{nullptr};
    const double* now_s{nullptr};
    void write(std::span<const std::uint8_t> bytes) override { link->write(bytes, *now_s); }
  };
  struct Hal {
    std::int64_t t_us{0};
    double now_s{0.0};
    double duty[2]{0.0, 0.0};
    bool enabled{false};
    rso::sim::RobotPlant* plant{nullptr};
    rso::sim::FaultyLink* f2h{nullptr};
  };

 private:
  void step_sim(double seconds);
  bool step_until(double max_seconds, const std::function<bool()>& done);
  void publish_sensors();
  [[nodiscard]] std::uint8_t fw_state_reported() const;

  // Simulation (owned; no ROS inside).
  rso::sim::SilConfig cfg_{};
  std::unique_ptr<rso::sim::RobotPlant> plant_;
  std::unique_ptr<rso::sim::FaultyLink> h2f_, f2h_;
  std::unique_ptr<rso::sim::Prng> plant_rng_, sensor_rng_;
  Hal hal_ctx_{};
  rso_hal_t hal_{};
  std::unique_ptr<rso_fw_t> fw_;
  Sink sink_{};
  std::unique_ptr<rso::host::TransportClient> client_;
  double sim_s_{0.0};
  std::int64_t sim_us_{0};

  // Joint state reconstructed from firmware telemetry (wrap-safe tick accumulation).
  std::string joint_[2];
  double pos_rad_[2]{0.0, 0.0};
  double vel_rad_s_[2]{0.0, 0.0};
  std::optional<std::int32_t> last_ticks_[2];
  rso::host::SteadyTime last_telemetry_rx_{};
  double rad_per_tick_{0.0};
  double max_wheel_rad_s_{12.0};

  // ROS side: sensor/diagnostic publishers on a node in the controller manager executor.
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr truth_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr fault_sub_;
  std::atomic<bool> link_cut_{false};
  double next_scan_s_{0.0}, next_imu_s_{0.0}, next_diag_s_{0.0};
};

}  // namespace rs_hardware
