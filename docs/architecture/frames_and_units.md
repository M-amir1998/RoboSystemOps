# Frames, units and time domains

Applies to every layer: firmware, protocol, host libraries, SIL, ROS packages and tools.

## Units (REP-103)

| Quantity | Unit | Notes |
|---|---|---|
| length, position | m | |
| angle | rad | yaw wrapped to (−π, π] in poses; wheel angle is unwrapped (continuous joint) |
| body linear velocity `v` | m/s | +x forward |
| body angular velocity `ω` | rad/s | +z counter-clockwise (left turn) |
| wheel angular velocity | rad/s | positive = drives the robot forward, for **both** wheels |
| encoder position | counts (ticks) | after ×4 quadrature decoding; 3200 counts per wheel revolution |
| motor command | duty ∈ [−1, 1] | firmware-internal; never sent by the host |
| wire wheel command | mrad/s (int32) | fixed-point on the wire; see the protocol spec |
| time on the wire | ms or µs (uint32, wrapping) | monotonic, sender-local, never compared across devices |

Name a variable after its unit wherever the unit could be ambiguous: `wheel_rad_s`, `ticks`, `duty`,
`ttl_ms`.

## Body axes and kinematics

Right-handed body frame with x forward, y left and z up. Wheel joints rotate about +y, so a positive
joint velocity moves the robot forward. A unit test checks this with a cross product
(`python/tests/test_robot_model.py`). With wheel radius `r` and track width `L`:

```
v = r (ω_R + ω_L) / 2          ω_L = (v − L ω / 2) / r
ω = r (ω_R − ω_L) / L          ω_R = (v + L ω / 2) / r
```

## Frame tree

Global frames follow REP-105: `map → odom → base_link`. Each edge has exactly **one** publisher:

| Edge | Publisher (ROS profiles) | Host SIL equivalent |
|---|---|---|
| `map → odom` | AMCL (saved-map profile) **or** SLAM Toolbox (mapping profile), never both | not estimated (SIL navigates in `odom`) |
| `odom → base_link` | robot_localization EKF (`publish_tf: true`); diff_drive_controller runs with `enable_odom_tf: false` | host wheel odometry |
| `base_link → *` | robot_state_publisher from the URDF below | static, from the same URDF parameters |

The robot-fixed tree below is generated from the expanded URDF by `robosystemops model check`.
`python/tests/test_docs_sync.py` fails if it drifts from the model.

<!-- BEGIN GENERATED TF TREE -->
```text
base_link
|-- caster_link  [fixed caster_joint, xyz=(-0.200, +0.000, +0.035)]
|-- chassis_link  [fixed chassis_joint, xyz=(+0.000, +0.000, +0.130)]
|-- imu_link  [fixed imu_joint, xyz=(+0.000, +0.000, +0.100)]
|-- laser_link  [fixed laser_joint, xyz=(+0.180, +0.000, +0.280)]
|-- left_wheel_link  [continuous left_wheel_joint, xyz=(+0.000, +0.180, +0.075)]
`-- right_wheel_link  [continuous right_wheel_joint, xyz=(+0.000, -0.180, +0.075)]
```
<!-- END GENERATED TF TREE -->

`base_link` sits on the ground plane midway between the wheel contact points, so the planar `odom`
pose is the robot pose without a vertical offset. There is no separate `base_footprint` frame.

## Time domains

| Clock | Used for | Never used for |
|---|---|---|
| **Monotonic steady time** (host `std::chrono::steady_clock`, MCU microsecond timer) | watchdogs, command TTL, freshness, timeouts, durations, rate control | message stamps shared across machines |
| **ROS time** (`/clock` in sim/replay, system time otherwise) | message header stamps, TF lookups | safety timeouts (it can pause or jump) |
| **UTC wall clock** | log lines, run manifests | anything control-related |

Rules:

1. Safety timeouts use steady time only. Host SIL scenarios inject ROS-clock jumps and pauses and
   check that the timeouts are unaffected.
2. Firmware and host timestamps are never compared directly. The host measures command age with its
   own steady clock. The firmware enforces expiry with its own monotonic clock.
3. Wrapping 32-bit timestamps are differenced with unsigned arithmetic (`(uint32_t)(now − then)`),
   which stays correct across one wrap. Tests cover the wrap.
4. A measurement is not used before the transform at its stamp exists. Stale (older than the
   configured horizon) or future-stamped data is rejected and counted.

## Covariance conventions

Odometry and IMU covariances are row-major 6×6 (`x y z roll pitch yaw`) and 3×3 matrices in SI
units squared. Unmeasured axes get a large variance (1e3), never zero. For a sensor that does not
provide an estimate, the first element is set to −1 per `sensor_msgs/Imu` convention.
