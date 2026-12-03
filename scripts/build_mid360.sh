#!/usr/bin/env bash
# Build the MID360 driver, Point-LIO and small_gicp relocalization in an isolated
# overlay (ros2_ws/mid360_install). Never starts devices, never needs sudo and never
# downloads sources: small_gicp is taken from the vendored copy instead of FetchContent.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
set -u
VENDOR="$ROOT/ros2_ws/src/mid360_vendor"
STAGE="$ROOT/ros2_ws/mid360_src"
case "$(uname -m)" in
  aarch64|x86_64) ;;
  *) echo "livox_ros_driver2 only ships aarch64/x86_64 SDK libraries" >&2; exit 1 ;;
esac
mkdir -p "$STAGE"
for pkg in livox_ros_driver2 point_lio small_gicp_relocalization; do
  rm -rf "${STAGE:?}/$pkg"
  cp -R "$VENDOR/$pkg" "$STAGE/$pkg"
done
cd "$ROOT/ros2_ws"
CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}" \
colcon --log-base mid360_log build --base-paths "$STAGE" \
  --executor sequential --build-base mid360_build --install-base mid360_install \
  --event-handlers console_direct+ \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    -DFETCHCONTENT_FULLY_DISCONNECTED=ON \
    "-DFETCHCONTENT_SOURCE_DIR_SMALL_GICP=$VENDOR/thirdparty/small_gicp"
