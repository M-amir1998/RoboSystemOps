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

### Fixed
- `PROJECT_STATUS.md` from the bootstrap commit contained double-encoded UTF-8 (a PowerShell
  round-trip); repaired, and `repo-check` now rejects mojibake and UTF-8 BOMs.
