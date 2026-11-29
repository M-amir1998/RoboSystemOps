# RoboSystemOps — Project Status

> This file records **observed evidence only**. Status vocabulary:
> `VERIFIED` (executed here, output inspected) · `IMPLEMENTED_NOT_RUN` (code/config exists, not executed
> in a suitable environment) · `BLOCKED` (cannot run here; blocker stated) · `EXPERIMENTAL` · `PLANNED`.
> The machine-readable registry is [docs/development/verification_registry.json](docs/development/verification_registry.json).

## Repository and identity

| Item | Value |
|---|---|
| Remote | `https://github.com/M-amir1998/RoboSystemOps` (public, pre-existing with MIT `LICENSE` commit `a27c654`) |
| Working branch | `develop` (pushed per milestone; `main` untouched until a reviewed merge) |
| Git identity | user-configured identity `M-amir1998` (unchanged; no global config edits) |
| GitHub auth | `gh` authenticated as `M-amir1998`; matches intended owner |
| Commit trailers | none — no tool co-author or generated-by trailers (project rule, spec §5) |

## Environment audit (2026-11-28, session 1)

| Resource | Observed | Budget / requirement | Result |
|---|---|---|---|
| OS | Windows 11 Pro (build 26300), x64 | — | — |
| CPU | Intel Core i5-1335U, 10 cores / 12 threads | build jobs ≤ 2 | OK |
| RAM | 15.6 GB total; **0.8–1.8 GB available** (other user applications resident) | 6 GB smoke target | **WARN** |
| Disk (C:) | **9.0 GB free at start, 7.4 GB ~30 min later** (system-managed pagefile growth, not project files) | 30 GB min free reserve | **FAIL** |
| Project footprint | ~150 MB (`.venv` 119 MB, `.cache` 30 MB) | 15 GB cache budget | OK |
| Compiler | MSVC 19.50.35729 (Visual Studio 2026 Build Tools, toolset 14.50) | C11 / C++20 | OK |
| CMake / Ninja | 3.31.6 / 1.11.1 (project venv, pip) | — | OK |
| Python | 3.14.0 (venv with system site-packages: numpy 2.3.5, matplotlib 3.10.7, Pillow 12.0.0, pytest 9.0.3, PyYAML 6.0.3) | ≥ 3.10 | OK |
| xacro | 2.1.1 (PyPI, BSD-3, R. Haschke) in venv | URDF expansion | OK |
| Secret scan | gitleaks 8.30.1 (official release, SHA-256 verified) in `.cache/tools` | before every push | OK |
| WSL | WSL 2 present; only `docker-desktop` distro (no Ubuntu) | Ubuntu 24.04 | **MISSING** |
| Docker | Docker Desktop CLI present; engine **stopped**; data disk 46 GB (pre-existing, not project-owned) | optional | not started |
| ROS 2 / Gazebo / ESP-IDF | not installed | Jazzy / Harmonic / pinned IDF | **MISSING** |

**Consequences (decided at audit time, not later):**

1. The disk reserve is already breached by the host environment, so **no large dependency provisioning**
   (ROS 2 Jazzy, Gazebo Harmonic, container images, ESP-IDF toolchain) is performed in this session.
   Pre-existing Docker data is not pruned (not project-owned). The project hard stop is 6 GB free
   (`configs/resource_budgets.yaml`, chosen with a ≤ 1 GB project footprint target).
2. Work proceeds on the **portable host path**: firmware core, wire protocol, safety state machines,
   ROS-free host libraries and a deterministic closed-loop host SIL, all built with MSVC.
3. ROS 2 / Nav2 / Gazebo integration stages were **BLOCKED** at audit time. Later in the session the
   user authorized Docker (unprivileged container, pinned `ros:jazzy-ros-base` digest), and the ROS 2
   Jazzy stages 11a–11c were built and tested there (`docs/reference/ros_environment.md`). Gazebo and
   ESP-IDF remain not provisioned.

## Milestones

| Stage | Scope | Status | Evidence |
|---|---|---|---|
| 1 | Repo foundation, tooling (`doctor`, `storage`, `repo-check`), budgets, progress files | VERIFIED (`288495f`, pushed) | `pytest` 35 passed; `ruff check` clean; `repo-check` PASS |
| 2 | Single-source robot parameters, URDF/xacro, frame/unit/time contracts, validation | VERIFIED off-ROS (xacro 2.1.1, `a935c4c`); colcon install BLOCKED | `robosystemops model check` PASS; `pytest` 59 passed |
| 15 | Motion graphics + README from recorded SIL runs | VERIFIED (host SIL) | `docs/assets/manifest.json` (trace SHA-256, git SHA, seed per asset) |
| 14 | Jenkinsfile (incl. ROS stage), ROS dev image, CI ROS stage script, CPU Dockerfile | Jenkins IMPLEMENTED_NOT_RUN; ROS image + `deployment/ci/ros_stage.sh` VERIFIED; CPU image IMPLEMENTED_NOT_RUN | no Jenkins server; `ros_stage.sh --clean` from an empty volume: exit 0, 141 s, 5 packages, 8 tests, 0 failures |
| 10 | Repeated-seed host-SIL benchmark (`robosystemops benchmark`) | VERIFIED (host SIL) | 15/15 runs pass; `docs/testing/sil_benchmark.md` |
| 12 | ESP32-S3 target sources (`firmware/esp32`): HAL on PCNT/MCPWM/UART/ADC, RX + 200 Hz control tasks, task watchdog | IMPLEMENTED_NOT_RUN | never compiled: no ESP-IDF toolchain |
| 16 | Hardware requirements, bring-up checklist, operations runbook | written; bring-up PLANNED (never executed) | `docs/hardware/`, `docs/operations/runbook.md` |
| 11a | ROS 2 Jazzy (container): `rs_hardware/RsoSilSystem` ros2_control SystemInterface (real firmware core + wire protocol + plant), generated controller config, SIL launch + launch test | VERIFIED (ROS 2 Jazzy container) | `colcon test`: SIL drive launch test (odometry bounded at 0.15 m, 2 mm observed), link-cut stop, mock backend bringup; GCC 13 Release + ASan/UBSan 232/232 |
| 11b | Nav2 SIL profile: generated occupancy map, robot_localization EKF (odom -> base_link), AMCL (map -> odom), NavFn + Regulated Pure Pursuit, stamped velocity output | VERIFIED (ROS 2 Jazzy container) | `test_nav_goal.py`: NavigateToPose dock -> pick_a SUCCEEDED (4/4 runs), truth 0.02-0.06 m from goal, AMCL 0.08-0.12 m / ≤ 0.09 rad from truth (bounds 0.25 m / 0.15 rad) |
| 11c | `rs_interfaces`, `rs_autonomy`: `rso_safety_node` (supervisor + arbiter + protective field, sole `cmd_vel` publisher) and `rso_mission_node` (MissionManager over Nav2, `ExecuteMission` action); firmware DISARMED until operator ARM | VERIFIED (ROS 2 Jazzy container) | `test_mission_e2e.py` (3 passing runs; 1 earlier run refused ARM because odometry was not yet fresh, test fixed to wait for it): two-station mission COMPLETED; E-stop while moving stopped the robot in 0.22–0.33 s, mission SAFETY_ABORT, no Nav2 goal left executing |
| 11d, 13 | lifecycle-managed autonomy nodes + QoS tests, SLAM Toolbox profile, serial MCU hardware backend, Gazebo | PLANNED / BLOCKED | Gazebo not provisioned |
| 7–9 | Deterministic closed-loop host SIL (plant, world, LiDAR, faulty links, real firmware + host stack), mission manager + labelled roadmap navigation stand-in, 17-scenario fault matrix with machine-checked expectations | VERIFIED (host SIL) | `robosystemops scenario run all`: 17/17 PASS; 232/232 C/C++ tests; pytest 117 passed; table in `docs/testing/fault_matrix.md` |
| 6 | ROS-free host libraries: kinematics + wrap-safe odometry, command arbiter + protective field, firmware transport client, safety supervisor, mission manager | VERIFIED (host: MSVC + Clang) | `host/tests` incl. transport client against the real firmware core over an in-memory link; see `docs/architecture/host_libraries.md` |
| 5 | Firmware safety FSM (session, arm/disarm, TTL + monotonic watchdog, controlled vs immediate stops, fault latching, explicit clear + rearm), TX queue, adversarial review with 30 confirmed findings fixed and pinned by tests | VERIFIED (host: MSVC + Clang + ASan) | firmware suite incl. `test_firmware.cpp` and `test_firmware_review.cpp`; see `docs/safety/firmware_state_machine.md` |
| 4 | Wire protocol v1: COBS + CRC-32C framing, bounded streaming decoder, typed fixed-point messages, independent Python reference, golden vectors, deterministic fuzz + libFuzzer | VERIFIED (host: MSVC + Clang, `22b730b`) | 97/97 C/C++ tests (MSVC, Clang); Python protocol tests pass; libFuzzer 6.0 M execs / 121 s, 0 crashes; see `docs/interfaces/wire_protocol.md` |
| 3 | Portable firmware wheel core (encoder, velocity estimate, slew, FF+PI anti-windup, stall/tracking detection), fake HAL, deterministic wheel plant, closed-loop SIL tests | VERIFIED (host: MSVC + Clang, `b7fc764`) | `host-release` 69/69; `host-asan` 69/69; `host-clang` (strict `-Wconversion` family, `-Werror`) 0 diagnostics, 69/69; `robosystemops lint --tidy` clean; metrics in `docs/firmware/wheel_control.md` |

## Verification ladder (spec §33)

| Rung | Status |
|---|---|
| 1. Host unit tests with fake clock/HAL | VERIFIED |
| 2. Deterministic closed-loop SIL (plant + protocol + firmware core) | VERIFIED: full robot host SIL, 17 scenarios |
| 3. ROS mock bringup | VERIFIED: mock_components backend, controllers active (`test_mock_bringup.py`) |
| 4. ROS + plant SIL | VERIFIED: ros2_control + firmware + plant; Nav2 + EKF + AMCL; safety-gated missions and E-stop |
| 5. Gazebo integration | BLOCKED (no Gazebo Harmonic; disk reserve) |
| 6. Cross-compiled MCU firmware | BLOCKED (sources exist in `firmware/esp32`; no ESP-IDF toolchain) |
| 7. MCU bench test / HIL | BLOCKED (no hardware) |
| 8. Low-speed physical robot tests | BLOCKED (no hardware) |

## Known limitations

- Host builds verified with MSVC 19.50 and Clang 20.1.8 (bundled with VS Build Tools, MSVC ABI), and
  with GCC 13.3 (Release with `-Werror`, ASan + UBSan) in the Ubuntu 24.04 container.
- No Jenkins server available; the Jenkinsfile is IMPLEMENTED_NOT_RUN until executed (its stage
  commands and scripts were run locally).
- ROS timing comes from a non-real-time container on Windows (no FIFO scheduling).
- Safety functions are educational and not certified; see `docs/safety/`.

## Release gate (spec §44) — assessment

The **initial full SIL release gate is NOT met** and no release tag was created:
- met: portable firmware/transport, fake HAL, watchdog/fault tests, closed-loop SIL, mission
  orchestration, safety gating, deterministic fault injection, diagnostics, measured CPU tests,
  four animations/figures from actual runs, README, secret scan, incremental pushes;
- met since the first assessment: ROS 2 Jazzy workspace (ros2_control, EKF, AMCL, Nav2, safety and
  mission nodes) built and tested in a container;
- not met: Jenkins executed; ESP32 cross-compile; Gazebo. The hero animation is a host-SIL run, not
  a Nav2/Gazebo run.

## Session-end evidence (2026-11-28)

| Item | Result |
|---|---|
| Branch / remote | `develop` on `M-amir1998/RoboSystemOps`, each milestone pushed and remote SHA verified |
| C/C++ tests | 232/232 (MSVC 19.50 Release, ASan, Clang 20.1.8 strict; GCC 13.3 Release and ASan+UBSan in Ubuntu 24.04) |
| ROS 2 Jazzy | 5 packages; 4 launch tests pass (SIL drive, mock bringup, Nav2 goal, mission + E-stop) from a clean build volume |
| Python tests | 126 passed (incl. SIL gate, determinism check, generated-artifact drift, Nav2 config checks) |
| SIL fault matrix | 17/17 scenarios PASS (`docs/testing/fault_matrix.md`); benchmark 15/15 seeded runs |
| Static analysis | see the session-end row below; clang-format/ruff clean |
| Fuzzing | libFuzzer 6.0 M execs / 121 s on the decoder, 0 crashes |
| Secret scan | gitleaks 8.30.1 tree + history clean before every push |
| Resources | project footprint < 1 GB outside Docker. At session end the Docker data this session created was removed by name: images `rso/ros-jazzy-dev:local` (5.13 GB) and `ros:jazzy-ros-base`, volume `rso_build`, and the build cache (4.12 GB, all entries from this session's image build). That is about 9.7 GB inside Docker's data disk. C: free space did not change (60.30 GB before and after), because the Docker Desktop disk image does not shrink by itself. Pre-existing volumes (two anonymous volumes from 13–14 Nov, four `supabase_*`) were left untouched |
| Static analysis (re-run at session end) | clang-tidy 25 sources, 0 findings, after fixing 19 findings that had accumulated in `host/` and `sim/` (`performance-enum-size` disabled for the C11 headers); 232/232 on host-release, host-asan and host-clang; 17/17 scenarios; pytest 126. These last fixes (defensive optional checks, no allocation in `convex_overlap`) were not re-run through the ROS stage, because the images had already been removed |
