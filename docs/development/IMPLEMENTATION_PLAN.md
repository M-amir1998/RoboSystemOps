# Implementation plan

This plan adapts the project's master stage table to the audited environment (see
[PROJECT_STATUS.md](../../PROJECT_STATUS.md)). The governing rule: **build the strongest system that can be
executed and verified here, and keep every ROS-specific layer a thin wrapper over ROS-free libraries**, so
that the ROS stages become integration work instead of re-implementation once a Jazzy host exists.

## Layering

```
python/robosystemops      operator CLI, scenario runner, reports, renderers   (Python, no ROS)
host/  (C++20)            transport client, kinematics/odometry, command arbitration,
                          safety supervisor, mission manager, diagnostics      (no ROS)
sim/   (C++20)            motor/body plant, world + synthetic LiDAR, faulty loopback link,
                          deterministic SIL scheduler                          (no ROS)
protocol/ (C11)           COBS framing, CRC-32C, message codec, golden vectors (no ROS, no OS)
firmware/core (C11)       wheel PI controller, encoder, watchdog, safety FSM   (no ROS, no OS)
firmware/hal  (C11)       HAL interface + fake HAL (host) + ESP32 HAL (target)
ros_ws/src/rs_*           ROS 2 Jazzy packages wrapping host/ + protocol/      (blocked here)
```

## Stage order (host-first)

| # | Scope | Verifiable here? |
|---|---|---|
| 1 | Foundation: budgets, `doctor`, `storage`, `repo-check`, status files | yes |
| 2 | Single-source robot parameters, URDF/xacro, frame/unit contracts, config validation | yes (xacro + checks) |
| 3 | Firmware core: encoder, wheel PI with anti-windup, slew limit, fake HAL/clock | yes |
| 4 | Wire protocol: framing, CRC-32C, codec, golden vectors (C + Python), fuzz smoke | yes |
| 5 | Firmware safety FSM: session, arm/disarm, command expiry, fault latching, explicit rearm | yes |
| 6 | Host libraries: transport client, kinematics/odometry, arbitration, supervisor | yes |
| 7 | SIL: plant, world/LiDAR, faulty link, scheduler, nominal closed loop | yes |
| 8 | Mission manager + clearly labelled navigation stand-in (not Nav2) | yes |
| 9 | Fault-injection scenario matrix with machine-checked expectations | yes (host SIL rows) |
| 10 | Timing instrumentation, benchmarks, reports | yes (host, not real-time) |
| 11 | ROS 2 packages (interfaces, hardware, bringup, Nav2/SLAM/EKF configs, tests) | **blocked** |
| 12 | Gazebo/RViz | **blocked** |
| 13 | ESP32/FreeRTOS target sources | compile **blocked**; sources reviewable |
| 14 | Jenkinsfile, Dockerfile | authored; execution **blocked** |
| 15 | Animations from SIL traces, README | yes (labelled host SIL) |

## Rules carried through every stage

- One actuator command path: arbitration → supervisor → wheel command → transport → firmware.
- Firmware never trusts the host: command TTL, monotonic watchdog, session, sequence checks.
- Steady time for every timeout; ROS/sim time only for stamps; wall clock only for logs.
- Deterministic: explicit seeds, a project-owned PRNG (no `std::*_distribution`), fixed steps.
- Ground truth only for evaluation; it never feeds estimation or control.
- Results, tables and animations are generated from recorded runs; nothing is drawn by hand.
