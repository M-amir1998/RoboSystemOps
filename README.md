# RoboSystemOps

**An autonomous mobile robot built as a system, from the mission down to the motor command:** a
portable MCU firmware core, a versioned wire protocol, a safety-oriented supervisor, mission
orchestration, and a deterministic closed-loop simulation that injects faults and checks how the
robot reacts.

![Hero: multi-station mission, link outage, firmware stops on its own, operator clears and re-arms, new mission](docs/assets/hero_mission.gif)

*Host SIL run `hero_mission`. The real firmware core, wire protocol and host stack drive a
deterministic plant. At t = 58 s the serial link is cut. The firmware's own watchdog stops the
wheels and latches the fault, and the host latches `MCU_LINK_LOST` and aborts the mission. After
an explicit operator **clear** and **arm**, a new mission returns the robot home. Navigation and
localization in the SIL are labelled stand-ins, not Nav2/AMCL.*

> **Scope and status.** The reference platform is Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic
> ([ADR 0001](docs/adr/0001-reference-platform.md)). The development machine could not
> provision it within the resource budget ([ADR 0002](docs/adr/0002-host-first-resource-guard.md)),
> so this release is **host-scoped**. Everything below the ROS layer is implemented and verified
> on the host. The ROS 2 packages (except the URDF description), Gazebo, the ESP32 target and
> hardware are **not done**, and [PROJECT_STATUS.md](PROJECT_STATUS.md) lists each item.

## What is verified

| Layer | Evidence |
|---|---|
| Firmware core (C11, no OS/heap): encoder, velocity estimate, FF + PI anti-windup, stall/tracking detection, safety state machine, command watchdog | 232 C/C++ tests on MSVC 19.50, Clang 20.1.8 (`-Wconversion` family, `-Werror`) and under AddressSanitizer; adversarial review with 30 confirmed findings, all fixed and pinned ([state machine](docs/safety/firmware_state_machine.md)) |
| Wire protocol v1: COBS + CRC-32C, bounded decoder, 13 fixed-point messages | independent C and Python implementations agree on golden vectors; libFuzzer 6 M execs with no crash ([spec](docs/interfaces/wire_protocol.md)) |
| Host libraries (C++20, ROS-free): arbiter, protective field, transport client, supervisor, mission manager | unit tests; transport client tested against the real firmware ([design](docs/architecture/host_libraries.md)) |
| Closed-loop host SIL + fault matrix | **17/17 scenarios pass** with machine-checked expectations ([fault matrix](docs/testing/fault_matrix.md)) |
| Robot description | URDF/xacro from one parameter file, physical and frame validation ([frames & units](docs/architecture/frames_and_units.md)) |

## Architecture

```
operator ─► mission manager ─► navigator (Nav2 in ROS │ roadmap stand-in in SIL)
                                   │ twist
teleop (authorized) ─► command arbiter ◄─ protective field (LiDAR)
                                   │ inhibits: estop > fault > not-active
                        safety supervisor ─► ARM / DISARM / CLEAR / ESTOP
                                   │ wheel speeds (mrad/s, TTL)
                        transport client ══ COBS + CRC-32C frames ══►  MCU firmware core
                                                                       session · seq · TTL
                                                                       monotonic watchdog
                                                                       wheel PI · stall/tracking
                        ◄══ telemetry · fault events · diagnostics ══  HAL ─► motor / encoder
```

There is one actuator path: nothing bypasses the arbiter, the supervisor or the firmware watchdog
([ADR 0003](docs/adr/0003-command-authority.md)). Stop requests are always honoured. Motion needs
an explicit, session-bound ARM, and the robot **never re-arms by itself**.

## Fault behaviour (host SIL, measured)

![Link outage: commands stop, firmware ramps down, drive disabled, fault latched](docs/assets/watchdog_fault.png)

| Scenario | Outcome |
|---|---|
| serial link lost while driving | firmware `CMD_TIMEOUT` 0.24 s after the outage, drive disabled after 0.56 s, stays latched after reconnect |
| host process frozen forever | firmware stops the robot on its own |
| corrupted / oversized / garbage frames | rejected and counted; mission unaffected |
| stale frames replayed after reconnect | all rejected (old session); robot stays disarmed |
| encoder freeze | stall/tracking latch, immediate cut 0.36 s after the fault |
| LiDAR dropout / localization loss | supervisor latches, controlled stop, mission aborted |
| ROS clock +1 h jump and pause | identical run (safety timers use steady time only) |
| forklift blocks the aisle | protective stop, blocked-edge replan, mission completes, no contact |

Each figure is regenerated from scenario runs ([full table](docs/testing/fault_matrix.md)).
Latencies have ±40 ms trace-sampling resolution.

<p>
<img src="docs/assets/dynamic_obstacle.gif" width="49%" alt="Dynamic obstacle: protective stop and replanning"/>
<img src="docs/assets/odometry_drift.png" width="49%" alt="Wheel odometry drift vs ground truth"/>
</p>

*Left: a forklift parks across the route, and the robot stops and reroutes. Right: wheel odometry
drifts 4.1 m over a 51 m mission with a 0.3 % wheel-radius error. This is why the stack needs
the localization layer (EKF + AMCL in ROS; a labelled oracle stand-in in the SIL).*

## Quickstart (verified on Windows 11; Linux commands are the same without `.exe`)

```powershell
py -3 -m venv --system-site-packages .venv
.\.venv\Scripts\python -m pip install -e ".[dev,viz]" cmake==3.31.6 ninja==1.11.1.4
.\.venv\Scripts\robosystemops doctor                              # toolchain, resources
.\.venv\Scripts\robosystemops build --preset host-release --test  # 232 C/C++ tests
.\.venv\Scripts\robosystemops scenario run all                     # 17 SIL scenarios
.\.venv\Scripts\python -m pytest -q                                # Python + SIL gate
$env:PYTHONPATH="python"; .\.venv\Scripts\python -m robosystemops_viz.render runs\<id> docs\assets
```

Other commands: `robosystemops lint --tidy`, `build --preset host-asan|host-clang|host-fuzz`,
`gen --check`, `model check`, `repo-check`, `storage status|clean --dry-run`,
`scenario matrix-report`, `report <run>`.

## Not done yet (honest list)

- **ROS 2 Jazzy packages**: interfaces, lifecycle nodes, `ros2_control` hardware interface,
  EKF/SLAM/AMCL, Nav2 bringup. Blocked: no Jazzy environment. The version rules they must follow
  are recorded in [ADR 0001](docs/adr/0001-reference-platform.md).
- **Gazebo / RViz**, **ESP32/FreeRTOS target**, **micro-ROS**, **CAN**, **Docker image build**,
  **Jenkins execution**: authored or planned but not run (see the status file).
- **Hardware / HIL**: none. No physical behaviour is claimed.

## Safety notice

Safety functions here are for education and engineering demonstration. They are **not
certified** to any standard. A software stop is not an emergency stop. Real hardware needs an
independent physical power cutoff, current-limited drivers and a qualified safety review.

## Repository map

`firmware/` C11 core, HAL, fake HAL · `protocol/` wire protocol · `host/` ROS-free host libs ·
`sim/` plant, world, SIL runner · `scenarios/` fault matrix · `python/` CLI, scenario runner,
renderers · `ros_ws/src/rs_description` URDF · `docs/` ADRs, specs, safety, evidence ·
`Jenkinsfile`.

License: MIT ([LICENSE](LICENSE)); third-party components: [docs/dependencies.md](docs/dependencies.md).
