# Changelog

All notable changes are recorded here. The project follows [Semantic Versioning](https://semver.org/).
No release has been tagged yet.

## [Unreleased]

### Added
- Repository foundation: resource budgets (`configs/resource_budgets.yaml`), `robosystemops` CLI with
  `doctor`, `storage status|clean` (dry-run by default) and `repo-check` (gitleaks, size cap, generated
  paths, personal-data patterns); progress files and a machine-readable verification registry.
- Robot description: single-source parameters (`rs_description/config/robot.yaml`), URDF/xacro with
  computed inertias, `robosystemops model check|urdf`, parameter/URDF validators (positive-definite
  inertia, single-rooted tree, wheel sign convention, footprint, timing consistency) and the
  frames/units/time-domain contract (`docs/architecture/frames_and_units.md`).

- Portable host build: CMake presets (`host-debug`, `host-release`, `host-asan`), MSVC/GCC/Clang
  warning policy with warnings-as-errors, pinned GoogleTest 1.17.0 (SHA-256, offline cache),
  `robosystemops build` (imports the MSVC environment on Windows) and `robosystemops gen`
  (generated `rso_fw/robot_params.h`, drift-tested).
- Firmware wheel core (C11): wrap-safe time helpers, 16-bit encoder accumulation, windowed velocity
  estimator, slew limiter, PID with feedforward and conditional-integration anti-windup, wheel
  channel with velocity + acceleration feedforward and latched stall/tracking detection, HAL
  interface and deterministic fake HAL.
- Simulation: deterministic PRNG, first-order wheel drive plant with fault hooks, step-response
  metrics; closed-loop tests of the real firmware wheel channel.

- Wire protocol v1 (`protocol/`, C11): COBS framing with 0x00 delimiter, CRC-32C, bounded
  byte-at-a-time decoder with resynchronization and per-error statistics, RFC 1982 sequence
  comparison, 13 fixed-size fixed-point message types with explicit little-endian codecs.
  Independent Python reference implementation, generated golden vectors (JSON + C++ include),
  deterministic mutation fuzz test and an optional libFuzzer target (`host-fuzz` preset).
  Specification in `docs/interfaces/wire_protocol.md`.

- Firmware application core (`rso_fw_t`): session handshake, ARM/DISARM/CLEAR_FAULTS/ESTOP,
  command validation (session, RFC 1982 sequence, range rejection, TTL), monotonic command
  watchdog, controlled stops (watchdog, disarm, reconnect, battery) vs immediate cuts (stall,
  tracking, timing, clock stuck, ESTOP), latched stable fault codes with FAULT_EVENT reporting,
  bounded whole-frame TX queue, telemetry and diagnostics. State machine and limitations in
  `docs/safety/firmware_state_machine.md`; ADR 0003 (single command path, firmware authority).

- Host libraries (`host/`, C++20, no ROS): diff-drive kinematics with curvature-preserving
  wheel limits and wrap-safe wheel odometry; command arbiter (estop > fault > not-active >
  authorized teleop > mission, source timeouts, velocity/acceleration/wheel limits on one
  path) with a scan-based protective field; firmware transport client (handshake with version
  check, heartbeat, telemetry freshness on host time, ACK tracking, automatic re-handshake that
  never re-arms); host safety supervisor (BOOT .. E_STOP_REQUESTED) and mission manager with
  bounded queue/history, duplicate-id rejection, bounded retries and safety abort.

- Host SIL (`sim/`, `rso_sil`): world with oriented boxes and scheduled dynamic obstacles, ray-cast LiDAR, robot plant with radius error/slip/gyro bias, faulty byte links (loss, latency, corruption, disconnect, injection, capture/replay), deterministic scheduler running the real firmware core and host stack; roadmap navigation stand-in (Dijkstra + pure pursuit, blocked-edge replanning, edge attach); scenario runner with provenance manifests and machine-checked expectations; 17-scenario fault matrix (`docs/testing/fault_matrix.md`).

- Renderer (`python/robosystemops_viz`) and README assets generated from recorded runs with a provenance manifest; Jenkinsfile and CPU Dockerfile (not yet executed).

- ROS 2 Jazzy integration (verified in an unprivileged container, `docs/reference/ros_environment.md`):
  `rs_hardware/RsoSilSystem` ros2_control SystemInterface that runs the real firmware core, wire
  protocol and plant behind the hardware interface (LiDAR, IMU, ground truth, diagnostics and a
  link-fault topic); ros2_control xacro (sil / mock backends); `rs_bringup` with a generated
  controller configuration and a SIL launch test (drive, odometry vs truth, link-cut stop).
  `deployment/docker/ros-jazzy.Dockerfile` pins the base image by digest.
- Nav2 SIL profile (`rs_bringup/launch/nav.launch.py`): occupancy map generated from the SIL
  world (`robosystemops gen`), robot_localization EKF, AMCL, NavFn + Regulated Pure Pursuit with
  stamped velocity output; NavigateToPose launch test judged on ground truth; mock-backend
  bringup test; configuration cross-checked against `robot.yaml` by the Python suite.
- Safety-gated ROS command path: `rs_interfaces` (FirmwareStatus, SafetyStatus, ExecuteMission),
  `rs_autonomy` with `rso_safety_node` (host supervisor + arbiter + protective field; the only
  `/diff_drive_controller/cmd_vel` publisher) and `rso_mission_node` (host MissionManager over Nav2
  NavigateToPose). The SIL hardware gains `auto_arm:=false` so the supervisor owns ARM/DISARM/ESTOP.
  `mission.launch.py` and an end-to-end launch test (mission completion, E-stop, no leaked goal).
  Safety limits and the station table are generated from `robot.yaml` and the SIL world.
- `robosystemops benchmark`: repeated-seed host-SIL runs aggregated into
  `docs/testing/sil_benchmark.md` (verdicts, mission time, clearance, step CPU time, environment).
- CI: `deployment/ci/ros_stage.sh` (ROS 2 Jazzy build + launch tests in an unprivileged container),
  wired into the Jenkinsfile `RUN_ROS` stage; `.dockerignore`; `reports/` ignored and rejected by
  `repo-check`.
- ESP32-S3 target sources (`firmware/esp32`, ESP-IDF v6.1.1, IMPLEMENTED_NOT_RUN: never compiled):
  HAL on PCNT/MCPWM/UART/ADC, RX task + 200 Hz control task with the task watchdog.
- Hardware requirements (`docs/hardware/bom.md`), bring-up checklist (`docs/hardware/bringup.md`,
  never executed) and the SIL operations runbook (`docs/operations/runbook.md`).
- README, dependencies, status and next steps updated for the ROS 2 layer.

### Fixed
- CPU Dockerfile: base pinned by digest; uses the image's existing UID-1000 `ubuntu` user.
- clang-tidy clean again (19 findings): checked optional access in the mission manager, no
  allocation in the noexcept `convex_overlap`, narrower loop bound, explicit snprintf discard.
- GCC 13 `-Wconversion` finding in the velocity estimator (found by the first Linux build).
- FetchContent no longer writes into the source tree when the repository is mounted read-only.
- Firmware (from the adversarial review, all pinned by tests): duty is now zeroed before the
  driver is disabled (a retained PWM register previously re-enabled at the pre-cut duty); stop
  completion is a plausibility check (zero setpoints, low duty, 50 ms dwell) so a frozen
  encoder cannot report a clean stop; a frozen clock still polls the ESTOP input and latches
  `CLOCK_STUCK`; configuration bounds for stop timeout and overrun limit; the battery monitor
  fails closed; sticky expiry for host freshness and command age (no 2^32 us aliasing);
  `fw_time_ms` is a true millisecond counter; NaN-safe PID; ramp-down starts from the measured
  speed; back-to-back samples no longer corrupt the speed estimate; ARM keeps the sequence
  baseline (only HELLO resets it).
- Build helper: on Windows the merged environment could hold both `PATH` and `Path`, which made
  the child process PATH undefined. Variables are now merged case-insensitively. The MSVC
  environment cache stores only the variables vcvars changes, never unrelated (possibly secret)
  ones.
- `PROJECT_STATUS.md` from the bootstrap commit contained double-encoded UTF-8 (a PowerShell
  round-trip); repaired, and `repo-check` now rejects mojibake and UTF-8 BOMs.
