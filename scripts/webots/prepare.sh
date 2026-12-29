#!/usr/bin/env bash
# Build the reusable ROS runtime without including the workspace or build tree.
set -euo pipefail
cd "$(dirname "$0")/../.."
source scripts/sim_environment.sh
docker image inspect roscar-navigation-test >/dev/null
id=$(docker create -v "$PWD/ros2_ws/src:/workspace/ros2_ws/src:ro" \
    -v "$PWD/scripts/webots:/setup:ro" roscar-navigation-test bash /setup/build.sh)
trap 'docker rm -f "$id" >/dev/null' EXIT
docker start -a "$id"
test "$(docker inspect -f '{{.State.ExitCode}}' "$id")" = 0
docker commit "$id" roscar-webots:humble
