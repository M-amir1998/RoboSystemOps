# Jenkins pipeline

`Jenkinsfile` (declarative). **Execution status: IMPLEMENTED_NOT_RUN.** No Jenkins server was
available during development, so no Jenkins run is claimed. Every stage calls a
`robosystemops` command, and each of those commands was executed locally on Windows 11
(MSVC/Clang). The Linux/GCC agent path has not been run.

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
| ROS 2 / ESP32 / Gazebo / docs | parameters `RUN_ROS`, `BUILD_ESP32`, `RUN_GAZEBO`, `RENDER_DOCS` | optional; ROS and ESP32 currently fail explicitly with "BLOCKED" instead of passing silently |

Policies: `disableConcurrentBuilds`, 60-minute timeout, 2 build jobs, bounded artifact retention,
compact artifacts only (JUnit, result/summary JSON, no raw traces). There are no GitHub Actions
workflows. The pipeline never flashes boards or drives actuators.
