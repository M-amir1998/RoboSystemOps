# ROS 2 environment used for verification

ROS 2 work runs in an unprivileged container on the Windows host. Docker Desktop was started with
the user's explicit authorization (2026-11-28). Nothing was installed on Windows or in WSL.

| Item | Value |
|---|---|
| Base image | `ros@sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6` (`ros:jazzy-ros-base`, Ubuntu 24.04) |
| Dev image | `deployment/docker/ros-jazzy.Dockerfile`, user `ubuntu` (UID 1000), `ROS_LOCALHOST_ONLY=1`, `ROS_DOMAIN_ID=42` |
| Compiler / CMake | GCC 13.3.0, CMake 3.28.3 |
| ros2_control / hardware_interface | 4.50.0 |
| diff_drive_controller | 4.43.1 |
| navigation2 | 1.3.14 |
| robot_localization / slam_toolbox | 3.8.4 / 2.8.5 |
| rclcpp | 28.1.23 |
| RMW | `rmw_fastrtps_cpp` 8.4.5 (default); `rmw_cyclonedds_cpp` 2.2.4 installed |
| RT scheduling | not available in the container ("Could not enable FIFO RT scheduling"): timings are not real-time |

## Commands (as executed)

```bash
docker build -f deployment/docker/ros-jazzy.Dockerfile -t rso/ros-jazzy-dev:local deployment/docker
docker volume create rso_build
docker run --rm -v "$REPO":/ws/repo:ro -v rso_build:/ws/build rso/ros-jazzy-dev:local bash -c '
  source /opt/ros/jazzy/setup.bash && cd /ws/build &&
  colcon build --base-paths /ws/repo/ros_ws/src --build-base ros_build --install-base ros_install &&
  colcon test  --base-paths /ws/repo/ros_ws/src --build-base ros_build --install-base ros_install &&
  colcon test-result --test-result-base ros_build --verbose'
```

The repository is mounted read-only and build outputs go to a Docker volume. After the session
the images and volume are removed (`docker rmi`, `docker volume rm`, `docker builder prune`), as
the user requested.
