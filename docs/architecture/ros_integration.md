# ROS 2 integration (Jazzy)

The ROS layer wraps the same ROS-free code that the host SIL runs: the firmware core, the wire
protocol, the transport client, the safety supervisor, the command arbiter and the mission manager.
ROS adds transport between processes, Nav2 and localization. It adds no second safety logic.

## Packages

| Package | Contents |
|---|---|
| `rs_description` | URDF/xacro from `config/robot.yaml`; ros2_control block with `sil` and `mock` backends |
| `rs_interfaces` | `FirmwareStatus`, `SafetyStatus`, `ExecuteMission` action |
| `rs_hardware` | `rs_hardware/RsoSilSystem`: a ros2_control `SystemInterface` that holds the transport client, an in-memory faulty byte link, the **real firmware core** and the plant |
| `rs_autonomy` | `rso_safety_node` (supervisor, arbiter, protective field) and `rso_mission_node` (mission manager over Nav2) |
| `rs_bringup` | launch profiles, generated configuration (controllers, safety limits, map, stations), launch tests |

## Launch profiles

| Profile | Adds | Arming |
|---|---|---|
| `sil.launch.py` | robot_state_publisher, ros2_control_node, joint_state_broadcaster, diff_drive_controller | `auto_arm:=true`: activating the hardware ARMs the firmware |
| `nav.launch.py` | robot_localization EKF, map_server, AMCL, Nav2 planner/controller/behaviors/BT navigator | as `sil` |
| `mission.launch.py` | `rso_safety_node`, `rso_mission_node`; Nav2 output redirected to `/rso/cmd_vel/nav` | `auto_arm:=false`: the firmware stays DISARMED until an operator calls `/rso_safety_node/arm` |

## Command path (ADR 0003)

```text
Nav2 controller/behaviors --TwistStamped--> /rso/cmd_vel/nav ----+
teleop (authorized only)  --TwistStamped--> /rso/cmd_vel/teleop -+--> rso_safety_node
                                                                       supervisor + arbiter + protective field
                                                                       |  (zeros every cycle when inhibited)
                                                                       v
                                       /diff_drive_controller/cmd_vel (one publisher)
                                                                       v
             diff_drive_controller -> RsoSilSystem::write() -> TransportClient -> wire protocol
                                       -> firmware core (TTL, watchdog, limits, fault latching)
```

`rso_safety_node` turns operator requests (`~/arm`, `~/disarm`, `~/clear_faults`, `~/estop`) into
firmware requests on `/rso/hw/request`. The hardware interface applies them in `read()`, on the
control thread. It reports the link and firmware state on `/rso/hw/status` every control cycle
(50 Hz). The supervisor judges freshness by when messages arrive on `steady_clock`, never by header
stamps. The firmware keeps its own watchdog. If the host stops sending, the firmware stops the
robot regardless of ROS (`test_sil_drive.py` cuts the link to show this).

## TF owners (one per edge)

| Edge | Owner |
|---|---|
| `map -> odom` | AMCL |
| `odom -> base_link` | robot_localization EKF (wheel vx/vy/yaw rate + gyro yaw rate; `diff_drive_controller` has `enable_odom_tf: false`) |
| `base_link -> sensors` | robot_state_publisher |

The map is rasterized from the SIL world (`robosystemops gen`), so `map` is the SIL world frame and
ground truth (`/sim/ground_truth`, evaluation only) can be compared with it directly.

## Launch tests (`colcon test --packages-select rs_bringup`)

| Test | What it shows |
|---|---|
| `test_sil_drive.py` | controllers come up; odometry agrees with ground truth; LiDAR published; cutting the link stops the robot through the firmware watchdog; diagnostics go STALE/ERROR |
| `test_mock_bringup.py` | the `mock_components` backend and the controller configuration are consistent |
| `test_nav_goal.py` | NavigateToPose around a shelf row; judged on ground truth and on AMCL vs truth |
| `test_mission_e2e.py` | nothing moves before ARM; the safety node is the only `cmd_vel` publisher; a two-station mission completes; E-stop while moving stops the robot, aborts the mission (SAFETY_ABORT) and leaves no Nav2 goal executing |

Observed numbers are in `PROJECT_STATUS.md` and the verification registry.

## Limitations

- `rso_safety_node` and `rso_mission_node` are plain `rclcpp` nodes, not lifecycle nodes. QoS
  compatibility tests and lifecycle-managed bringup are not done yet.
- The container has no real-time scheduling ("Could not enable FIFO RT scheduling"). Timing
  results are not real-time evidence.
- After the link is cut, deactivating the hardware reports an error: the firmware cannot confirm
  DISARM. This fails closed, but shutdown logs an error.
- SLAM Toolbox is installed in the image, but no mapping profile has been run. Gazebo is not used.
  The plant is the deterministic SIL plant (`docs/architecture/sil_fidelity.md`).
