#!/usr/bin/env bash
# Record one navigation run for offline analysis. Subscribes only: no motion, mode or replay.
# Run on the vehicle: record_navigation_run.sh start [minutes] | stop | status
# Stop before opening the bag: any SQLite reader locks it and the recorder aborts.
set -eo pipefail
unit=roscar-nav-record
out="$HOME/ROSCAR-recordings"
case "${1:-status}" in
  start)
    minutes=${2:-30}
    [[ "$minutes" =~ ^[0-9]+$ && "$minutes" -ge 1 && "$minutes" -le 60 ]] || { echo "minutes: 1-60" >&2; exit 2; }
    if systemctl --user is-active -q "$unit"; then echo "Already recording" >&2; exit 1; fi
    [[ $(df --output=avail -k "$HOME" | tail -1) -gt 5000000 ]] || { echo "Less than 5 GB free" >&2; exit 1; }
    mkdir -p "$out"
    bag="$out/nav-$(date +%Y%m%d-%H%M%S)"
    topics="/joy /robot/state /control/state /robot/cmd_vel /control/cmd_vel_request /chassis/cmd_vel /cmd_vel
      /chassis/serial_tx /odom /imu/data_raw /PowerVoltage /tf /tf_static /scan /map
      /navigation/state /navigation/goal_pose /navigation/active_goal /navigation/lio_odom /navigation/lio_state
      /navigation/localization_health /navigation/cmd_vel_raw /navigation/cmd_vel_request /clicked_point
      /plan /unsmoothed_plan /transformed_global_plan /local_costmap/costmap /global_costmap/costmap
      /behavior_tree_log /rosout"
    systemctl --user reset-failed "$unit" 2>/dev/null || true
    # Normal priority: at nice 15 it lost most /tf and the resends loaded navigation (2026-12-24).
    # SIGINT closes the bag cleanly.
    systemd-run --user -q --unit="$unit" -p KillSignal=SIGINT -p TimeoutStopSec=20 \
      -p RuntimeMaxSec="${minutes}min" bash -c "source /opt/ros/humble/setup.bash
        source \$HOME/ROSCAR-current/install/setup.bash
        export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-182} ROS_LOCALHOST_ONLY=0
        exec ros2 bag record --include-hidden-topics -o '$bag' $(echo $topics)"
    echo "Recording to $bag, stops by itself after $minutes min" ;;
  stop)
    systemctl --user stop "$unit" || true
    ls -dt "$out"/nav-* | head -1 ;;
  status)
    systemctl --user is-active "$unit" || true
    last=$(ls -dt "$out"/nav-* 2>/dev/null | head -1)
    [[ -z "$last" ]] || du -sh "$last" ;;
  *) echo "usage: $0 start [minutes] | stop | status" >&2; exit 2 ;;
esac
