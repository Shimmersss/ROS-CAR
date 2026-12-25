#!/usr/bin/env bash
# Build the chassis driver from a disposable staged copy.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
set -u
STAGE="$ROOT/ros2_ws/chassis_src"
# WHEELTEC sources are not redistributed: taken from the local vendor archive (WHEELTEC_SRC), then patched.
python3 "$ROOT/scripts/prepare_chassis_source.py" "$STAGE"
cd "$ROOT/ros2_ws"
colcon --log-base chassis_log build --base-paths "$STAGE" \
  --build-base chassis_build --install-base chassis_install \
  --event-handlers console_direct+ --cmake-args -DBUILD_TESTING=OFF
