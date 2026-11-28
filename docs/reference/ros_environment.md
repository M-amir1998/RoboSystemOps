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
docker run --rm --shm-size=1g -v "$REPO":/ws/repo:ro -v rso_build:/ws/build rso/ros-jazzy-dev:local bash -c '
  source /opt/ros/jazzy/setup.bash && cd /ws/build &&
  colcon --log-base ros_log build --base-paths /ws/repo/ros_ws/src --build-base ros_build --install-base ros_install &&
  colcon --log-base ros_log test --base-paths /ws/repo/ros_ws/src --build-base ros_build --install-base ros_install &&
  colcon test-result --test-result-base ros_build --verbose'
```

The repository is mounted read-only and build outputs go to the named volume `rso_build`.
`--shm-size=1g` gives Fast DDS shared-memory transport room for the Nav2 node set.

Cleanup at the end of the session (as the user requested) removes only what this project created,
by name: `docker rmi rso/ros-jazzy-dev:local ros:jazzy-ros-base` and `docker volume rm rso_build`,
plus the build cache (`docker builder prune`, which is daemon-wide). `docker system prune` and
`docker volume prune` are not used: the daemon also holds data that does not belong to this project.

Result on 2026-11-28: about 9.7 GB freed inside Docker's data disk (images 5.16 GB, build cache
4.12 GB, `rso_build` about 0.4 GB). Free space on the Windows drive was unchanged, because the
Docker Desktop disk image is not compacted automatically. Rebuild when needed with
`deployment/ci/ros_stage.sh --clean`.
