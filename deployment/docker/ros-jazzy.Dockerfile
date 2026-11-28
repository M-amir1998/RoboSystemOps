# ROS 2 Jazzy development/test image for ros_ws (CPU only, unprivileged).
# Base pinned by digest (pulled 2026-11-28). Package versions installed by apt are recorded in
# docs/reference/ros_environment.md after each build (`dpkg -l 'ros-jazzy-*'`).
FROM ros@sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6
ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake ninja-build git python3-colcon-common-extensions python3-pytest \
      ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-controller-manager \
      ros-jazzy-xacro ros-jazzy-robot-state-publisher \
      ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
      ros-jazzy-robot-localization ros-jazzy-slam-toolbox \
      ros-jazzy-diagnostic-updater ros-jazzy-diagnostic-aggregator \
      ros-jazzy-launch-testing-ament-cmake ros-jazzy-launch-testing-ros \
      ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-rosbag2-storage-mcap \
    && rm -rf /var/lib/apt/lists/*
# Ubuntu 24.04 images ship an unprivileged 'ubuntu' user with UID 1000.
RUN install -d -o ubuntu -g ubuntu /opt/rso
USER ubuntu
WORKDIR /opt/rso
ENV ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1 CMAKE_BUILD_PARALLEL_LEVEL=2
