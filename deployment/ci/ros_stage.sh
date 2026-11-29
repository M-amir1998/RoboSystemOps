#!/usr/bin/env bash
# CI stage: ROS 2 Jazzy colcon build + launch tests in an unprivileged container.
# Never flashes hardware or drives actuators. JUnit results are copied to reports/ros/.
#
# Environment overrides:
#   RSO_ROS_IMAGE   image tag to build/use        (default rso/ros-jazzy-dev:ci)
#   RSO_ROS_VOLUME  build-output volume           (default rso_build_ci; removed with --clean)
#   RSO_REPO_MOUNT  repository path as the Docker CLI/engine sees it (default: the repo root)
set -euo pipefail
repo=$(cd "$(dirname "$0")/../.." && pwd)
image=${RSO_ROS_IMAGE:-rso/ros-jazzy-dev:ci}
volume=${RSO_ROS_VOLUME:-rso_build_ci}
mount=${RSO_REPO_MOUNT:-$repo}

docker build -f "$mount/deployment/docker/ros-jazzy.Dockerfile" -t "$image" "$mount/deployment/docker"
docker volume create "$volume" > /dev/null
docker run --rm -u 0 -v "$volume":/ws/build "$image" chown 1000:1000 /ws/build
status=0
docker run --rm --shm-size=1g -v "$mount":/ws/repo:ro -v "$volume":/ws/build "$image" \
  bash /ws/repo/deployment/ci/ros_colcon.sh || status=$?

mkdir -p "$repo/reports/ros"
cid=$(docker create -v "$volume":/ws/build "$image")
for pkg in rs_bringup; do
  docker cp "$cid:/ws/build/ros_build/$pkg/test_results" "$mount/reports/ros/$pkg" || true
done
docker rm "$cid" > /dev/null
if [ "${1:-}" = "--clean" ]; then docker volume rm "$volume" > /dev/null; fi
exit "$status"
