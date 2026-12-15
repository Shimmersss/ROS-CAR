#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Intended for Jetson/Linux ROS environment. No chassis or perception start here.
# Default lidar:=mid360 starts the MID360 driver and Point-LIO; lidar:=n10p keeps the N10P chain.
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "${PERCEPTION_INSTALL:-$ROOT/install}/setup.bash"
if [[ -f "$ROOT/ros2_ws/radar_install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$ROOT/ros2_ws/radar_install/setup.bash"
fi
# MID360 driver, Point-LIO and small_gicp (scripts/build_mid360.sh); default lidar:=mid360.
if [[ -f "$ROOT/ros2_ws/mid360_install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$ROOT/ros2_ws/mid360_install/setup.bash"
fi
# A board with a shared MID360 install can override only the registration node.
if [[ -f "$ROOT/ros2_ws/gicp_install/local_setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$ROOT/ros2_ws/gicp_install/local_setup.bash"
fi
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-182}"
exec ros2 launch navigation_bringup navigation.launch.py "$@"
