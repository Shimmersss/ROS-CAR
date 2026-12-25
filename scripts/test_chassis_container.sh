#!/usr/bin/env bash
# Build a disposable copy from the local vendor archive plus our patch.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VENDOR="${WHEELTEC_SRC:-$ROOT/JP6.2_wheeltec_ros2_src_20260903}"
[[ -d "$VENDOR/turn_on_wheeltec_robot" ]] || { echo "需要本机轮趣原厂包：$VENDOR（或设置 WHEELTEC_SRC）" >&2; exit 2; }
docker build --platform linux/arm64 -f "$ROOT/deploy/chassis-test.Dockerfile" -t roscar-chassis-test "$ROOT/deploy"
docker run --rm --platform linux/arm64 \
  -e WHEELTEC_SRC=/vendor -v "$VENDOR:/vendor:ro" \
  -v "$ROOT/ros2_ws/src/chassis_vendor:/workspace/ros2_ws/src/chassis_vendor:ro" \
  -v "$ROOT/deploy/patches:/workspace/deploy/patches:ro" \
  -v "$ROOT/scripts:/workspace/scripts:ro" -v "$ROOT/tests:/workspace/tests:ro" \
  roscar-chassis-test bash -c '
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    python3 /workspace/scripts/prepare_chassis_source.py /tmp/chassis/src
    cd /tmp/chassis
    colcon build --base-paths src --cmake-args -DBUILD_TESTING=OFF
    python3 /workspace/tests/test_vendor_frames.py /tmp/chassis/src/turn_on_wheeltec_robot/src/wheeltec_robot.cpp
  '
