#!/usr/bin/env bash
# Run in the onboard ROS environment. Record only, no replay or mode changes.
set -euo pipefail
bag=${1:-"$HOME/nav-cal-$(date +%Y%m%d-%H%M%S)"}
[[ ! -e "$bag" ]] || { echo "Already exists: $bag" >&2; exit 1; }
echo "Bag: $bag"
exec ros2 bag record -o "$bag" /joy /robot/state /control/state /navigation/state \
    /navigation/goal_pose /navigation/active_goal /navigation/localization_health \
    /navigation/cmd_vel_raw /navigation/cmd_vel_request /chassis/cmd_vel /cmd_vel \
    /odom /navigation/lio_odom /scan /tf /tf_static /plan /chassis/serial_tx
