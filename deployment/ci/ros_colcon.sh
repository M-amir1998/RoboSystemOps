#!/usr/bin/env bash
# Runs inside the ROS 2 Jazzy dev container (deployment/docker/ros-jazzy.Dockerfile):
# repository read-only at /ws/repo, build outputs in the /ws/build volume.
set -euo pipefail
set +u  # the ROS setup scripts read unset variables
source /opt/ros/jazzy/setup.bash
set -u
cd /ws/build
paths=(--base-paths /ws/repo/ros_ws/src --build-base ros_build --install-base ros_install)
colcon --log-base ros_log build "${paths[@]}" --event-handlers console_cohesion+
colcon --log-base ros_log test "${paths[@]}" --event-handlers console_cohesion+
colcon test-result --test-result-base ros_build --verbose
