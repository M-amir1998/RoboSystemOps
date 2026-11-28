# Jenkins pipeline

`Jenkinsfile` (declarative). **Execution status: IMPLEMENTED_NOT_RUN.** No Jenkins server was
available during development, so no Jenkins run is claimed. Every stage calls a
`robosystemops` command or a script in `deployment/ci/`, and each of those was executed locally:
the `robosystemops` stages on Windows 11 (MSVC/Clang), the portable core with GCC 13 in an
Ubuntu 24.04 container, and `deployment/ci/ros_stage.sh --clean` from an empty build volume
(exit 0 in 141 s: 5 packages, 8 tests, 0 failures).

| Stage | Command | Required |
|---|---|---|
| Environment | venv + `pip install -e ".[dev,viz]"`, `robosystemops doctor --json` | yes |
| Secret scan & hygiene | `robosystemops repo-check` (gitleaks tree + history) | yes |
| Generated files | `robosystemops gen --check` | yes |
| Portable core | `robosystemops build --preset host-release --test` | yes |
| Sanitizers | `--preset host-asan` (ASan + UBSan on GCC/Clang) | yes |
| Clang strict + lint | `--preset host-clang`, `robosystemops lint --tidy` | yes |
| Python tests | `pytest` incl. the SIL gate (JUnit report) | yes |
| SIL fault matrix | `robosystemops scenario run all` + `matrix-report` | yes |
| ROS 2 Jazzy | `RUN_ROS`: `deployment/ci/ros_stage.sh --clean` builds the dev image (pinned digest), runs `colcon build` + `colcon test` in an unprivileged container (repository read-only), copies JUnit to `reports/ros/` | optional (needs Docker and ~6 GB for the image) |
| ESP32 / Gazebo / docs | `BUILD_ESP32`, `RUN_GAZEBO`, `RENDER_DOCS` | optional; ESP32 fails explicitly with "BLOCKED" instead of passing silently |

Policies: `disableConcurrentBuilds`, 60-minute timeout, 2 build jobs, bounded artifact retention,
compact artifacts only (JUnit, result/summary JSON, no raw traces). There are no GitHub Actions
workflows. The pipeline never flashes boards or drives actuators.
