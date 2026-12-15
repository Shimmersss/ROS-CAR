#!/usr/bin/env bash
set -eo pipefail
export DEBIAN_FRONTEND=noninteractive
apt-get -qq update
apt-get -qq --no-install-recommends install -y \
    ros-humble-pcl-ros ros-humble-pcl-conversions libgoogle-glog-dev libpcl-dev libapr1-dev python3-dev
# Humble's obstacle filter can deadlock when linked to the older tf2 core.
apt-get -qq --no-install-recommends install -y \
    ros-humble-tf2 ros-humble-tf2-ros ros-humble-tf2-msgs ros-humble-tf2-py ros-humble-tf2-sensor-msgs ros-humble-rmw-cyclonedds-cpp
apt-get clean
source /opt/ros/humble/setup.bash
vendor=/workspace/ros2_ws/src/mid360_vendor
mkdir -p /tmp/mid360/src
for package in livox_ros_driver2 point_lio small_gicp_relocalization; do
    cp -R "$vendor/$package" /tmp/mid360/src/
done
cd /tmp/mid360
CMAKE_BUILD_PARALLEL_LEVEL=1 colcon build --base-paths src --executor sequential \
    --event-handlers console_direct+ --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    -DFETCHCONTENT_FULLY_DISCONNECTED=ON "-DFETCHCONTENT_SOURCE_DIR_SMALL_GICP=$vendor/thirdparty/small_gicp"
rm -rf /tmp/mid360/{src,build,log} /var/lib/apt/lists/*
