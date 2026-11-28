# ADR 0001 — Reference platform: Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic

- Status: accepted (2026-11-28)
- Evidence: [docs/reference/platform_facts.md](../reference/platform_facts.md), a dated snapshot of
  facts checked against official sources. None of it has been executed on the current host.

## Decision

| Layer | Choice | Why (verified facts) |
|---|---|---|
| OS | Ubuntu 24.04 Noble (amd64) | Jazzy Tier 1 with apt binaries |
| ROS 2 | Jazzy Jalisco (LTS, May 2024 – May 2029) | LTS. Kilted is non-LTS and was voted EOL on 2026-11-30. Lyrical (LTS) is Tier 3 on Noble and pairs with Ubuntu 26.04 |
| Simulator | Gazebo Harmonic (LTS, EOL May 2029) via `ros-jazzy-ros-gz`, `gz_ros2_control` | the only Gazebo release marked "recommended" for Jazzy |
| Middleware | `rmw_fastrtps_cpp` (default); `rmw_cyclonedds_cpp` as the comparison RMW | both ship as Jazzy binaries |
| Bags | rosbag2 with MCAP (Jazzy default) | |
| MCU toolchain | ESP-IDF **v6.0.x** on ESP32-S3 | micro-ROS Jazzy is tested on IDF v5.2–v6.0, and v6.1 is untested |
| CAN | classic CAN 2.0 only (ESP32/S3 TWAI), external transceiver | ESP32/S3 TWAI has no CAN FD |

## Version-sensitive rules for the ROS stages

These come from source-level verification, where the docs and the code disagree:

1. `hardware_interface::SystemInterface::on_init` takes
   `const hardware_interface::HardwareComponentInterfaceParams &` (ros2_control ≥ 4.34). The
   control.ros.org snippet that uses `HardwareComponentParams` does not compile as an override.
   Declare interfaces in the URDF `<ros2_control>` tag; `export_*_interfaces` is deprecated.
2. Jazzy `diff_drive_controller` accepts only `geometry_msgs/msg/TwistStamped` on `~/cmd_vel`.
   Nav2 Jazzy defaults to `enable_stamped_cmd_vel: false`, so every Nav2 velocity node must set it to
   `true`, or the controller silently drops commands.
3. Nav2 DWB plugin string is `dwb_core::DWBLocalPlanner`. The migration guide's
   `nav2_dwb_controller::DWBLocalPlanner` is not a registered class.
4. Disable diff_drive limits with `.NAN`. `has_*_limits` is deprecated but still read in 4.43.1.
5. Nav2 lifecycle manager `autostart` defaults to `false`; set it explicitly.
6. ESP-IDF FreeRTOS stack depths are in **bytes**, and the default tick is 100 Hz. The Task WDT only
   warns unless `CONFIG_ESP_TASK_WDT_PANIC` is set. Use the new drivers (`driver/pulse_cnt.h`,
   `driver/mcpwm_prelude.h`, `esp_twai.h`), because the legacy PCNT/MCPWM drivers were removed in
   v6.0.

## Alternatives considered

- **Lyrical + Ubuntu 26.04 + Gazebo Jetty**: newer LTS with a CPU lidar in Jetty. Rejected for now:
  it needs an OS upgrade, and the ecosystem (Nav2, micro-ROS) is younger on it. Switching requires a
  new ADR and compatibility tests.
- **Kilted**: non-LTS and EOL at the end of November 2026.

## Consequences

The ROS packages target Jazzy APIs exactly. Until a Jazzy host exists they stay `BLOCKED`
(ADR 0002), and no ROS-dependent behaviour is claimed.
