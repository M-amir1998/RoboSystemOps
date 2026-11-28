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

### Fixed
- Build helper: on Windows the merged environment could hold both `PATH` and `Path`, which made
  the child process PATH undefined. Variables are now merged case-insensitively. The MSVC
  environment cache stores only the variables vcvars changes, never unrelated (possibly secret)
  ones.
- `PROJECT_STATUS.md` from the bootstrap commit contained double-encoded UTF-8 (a PowerShell
  round-trip); repaired, and `repo-check` now rejects mojibake and UTF-8 BOMs.
