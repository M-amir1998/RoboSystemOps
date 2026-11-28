# Dependencies and licenses

Pinned versions are what this repository was verified with; "role" says whether a component is
redistributed, linked, or only used as a development tool. Updated in the same change that adds a
dependency.

| Component | Version | License | Role | Source |
|---|---|---|---|---|
| PyYAML | ≥ 6.0 (verified 6.0.3) | MIT | runtime (CLI) | PyPI |
| pytest | ≥ 8.0 (verified 9.0.3) | MIT | dev/test | PyPI |
| Ruff | 0.8.6 | MIT | dev/lint | PyPI |
| xacro | 2.1.1 | BSD-3-Clause | dev (URDF expansion off-ROS) | PyPI |
| jsonschema | ≥ 4.20 (verified 4.26.0) | MIT | dev/test | PyPI |
| CMake (pip wheel) | 3.31.6 | BSD-3-Clause | build tool | PyPI `cmake` |
| Ninja (pip wheel) | 1.11.1.4 | Apache-2.0 | build tool | PyPI `ninja` |
| gitleaks | 8.30.1 | MIT | dev tool (secret scan), not redistributed | GitHub release, SHA-256 verified |
| GoogleTest | 1.17.0 | BSD-3-Clause | test-only, fetched at configure time (not redistributed) | GitHub release, SHA-256 `65fab701…b27c` |
| MSVC (VS 2026 Build Tools) | 19.50.35729 | proprietary (host toolchain) | build tool on Windows | pre-installed |
| NumPy | ≥ 1.26 (verified 2.3.5) | BSD-3-Clause | optional (reports/rendering) | PyPI |
| Matplotlib | ≥ 3.8 (verified 3.10.7) | Matplotlib (PSF-style) | optional (rendering) | PyPI |
| Pillow | ≥ 10.0 (verified 12.0.0) | MIT-CMU | optional (rendering) | PyPI |

## ROS 2 / container layer (used, not redistributed)

| Component | Version | License | Role | Source |
|---|---|---|---|---|
| `ros:jazzy-ros-base` image | digest `sha256:5147d3ae…bad6` (Ubuntu 24.04) | various (Apache-2.0 / BSD for ROS core) | dev/CI container base | Docker Hub official image |
| ROS 2 Jazzy rclcpp / rclpy | 28.1.23 / Jazzy | Apache-2.0 | linked by `rs_hardware`, `rs_autonomy`; tests | apt (packages.ros.org) |
| ros2_control / hardware_interface | 4.50.0 | Apache-2.0 | linked by `rs_hardware` | apt |
| ros2_controllers (diff_drive_controller) | 4.43.1 | Apache-2.0 | runtime | apt |
| navigation2 | 1.3.14 | Apache-2.0 (some packages BSD/LGPL; see upstream) | runtime | apt |
| robot_localization | 3.8.4 | BSD-3-Clause | runtime | apt |
| slam_toolbox | 2.8.5 | LGPL-2.1 | installed in the image, not used yet | apt |
| `ubuntu:24.04` image | digest `sha256:562111b8…9e6b` | various | CPU image base (not built) | Docker Hub official image |
| ESP-IDF | v6.1.1 (target, not installed) | Apache-2.0 | ESP32-S3 build (planned) | Espressif |
