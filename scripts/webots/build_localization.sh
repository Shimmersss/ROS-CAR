#!/usr/bin/env bash
# Rebuild only the localization package when the existing simulator image predates
# bounded registration retries. No downloads or changes to the vendor tree.
set -eo pipefail
source /opt/ros/humble/setup.bash
source /tmp/mid360/install/setup.bash
vendor=/workspace/ros2_ws/src/mid360_vendor
mkdir -p /tmp/sim-local
cd /tmp/sim-local
cp -R "$vendor/small_gicp_relocalization" src
CMAKE_BUILD_PARALLEL_LEVEL=1 colcon build --base-paths src --executor sequential \
    --install-base /tmp/webots-overlay --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    -DFETCHCONTENT_FULLY_DISCONNECTED=ON "-DFETCHCONTENT_SOURCE_DIR_SMALL_GICP=$vendor/thirdparty/small_gicp"
