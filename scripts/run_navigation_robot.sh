#!/usr/bin/env bash
# Robot "navigation" mode: chassis + MID360 goal navigation (+ voice stop, + Foxglove).
# Gemini depth obstacles are optional. No person perception or follower runs here.
# It takes the same lock as start_project.sh,
# so visual following and navigation can never run at the same time.
# Motion: MOTION_ENABLED=true plus explicit /control/set_mode EXTERNAL and /control/authorize;
# nothing is armed automatically. With NAV_GAMEPAD=true (default: DEMO_GAMEPAD) the navigation
# runtime owns /chassis/cmd_vel instead: LB+START = gamepad driving (ROS_CONTROL, e.g. for
# mapping), LB+Y or /robot/set_mode NAVIGATION = map goals, B or /robot/stop = stop.
# Defaults use the ESTIMATED mount and guard profile (user request 2026-12-03, not measured):
# mid360_estimate.yaml / safety_estimate.yaml with confirmations and allow_infinite_clear on.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-182}" ROS_LOCALHOST_ONLY=0 ROSCAR_WS="$ROOT/ros2_ws"
export SERIAL_PORT="${SERIAL_PORT:-/dev/wheeltec_controller}" CAR_MODE="${CAR_MODE:-mini_akm}"
MOTION_ENABLED="${MOTION_ENABLED:-false}"
WITH_CHASSIS="${WITH_CHASSIS:-true}"
WITH_VOICE="${WITH_VOICE:-true}"
NAV_GEMINI_OBSTACLES="${NAV_GEMINI_OBSTACLES:-false}"
NAV_RECTANGULAR_FOOTPRINT="${NAV_RECTANGULAR_FOOTPRINT:-true}"
NAV_GAMEPAD="${NAV_GAMEPAD:-${DEMO_GAMEPAD:-false}}"
WITH_FOXGLOVE="${WITH_FOXGLOVE:-true}"
VOICE_ESTOP_ENABLED="${VOICE_ESTOP_ENABLED:-false}"
NAV_SHARE="$ROOT/install/navigation_bringup/share/navigation_bringup/config"
MID360_CONFIG="${MID360_CONFIG:-$NAV_SHARE/mid360_estimate.yaml}"
NAV_SAFETY_CONFIG="${NAV_SAFETY_CONFIG:-$NAV_SHARE/safety_estimate.yaml}"
NAV_MAP="${NAV_MAP:-}" NAV_CLOUD_MAP="${NAV_CLOUD_MAP:-}"
NAV_MODE="${NAV_MODE:-$([[ -n "$NAV_MAP" ]] && echo localization || echo mapping)}"
for value in "$MOTION_ENABLED" "$WITH_CHASSIS" "$WITH_VOICE" "$WITH_FOXGLOVE" \
             "$VOICE_ESTOP_ENABLED" "$NAV_GEMINI_OBSTACLES" "$NAV_RECTANGULAR_FOOTPRINT" "$NAV_GAMEPAD"; do
  [[ "$value" == true || "$value" == false ]] || { echo "Boolean switches must be true/false: $value" >&2; exit 2; }
done
[[ "$WITH_CHASSIS" == true || "$MOTION_ENABLED" == false ]] || {
  echo 'WITH_CHASSIS=false requires MOTION_ENABLED=false' >&2; exit 2;
}
[[ "${GAMEPAD_DEVICE_ID:-0}" =~ ^[0-9]+$ ]] || { echo 'GAMEPAD_DEVICE_ID must be a non-negative integer' >&2; exit 2; }
[[ "$NAV_MODE" == mapping || "$NAV_MODE" == localization ]] || { echo 'NAV_MODE must be mapping or localization' >&2; exit 2; }
[[ -f "$MID360_CONFIG" ]] || { echo "Missing $MID360_CONFIG (see docs/MID360导航接入.md)" >&2; exit 2; }
[[ -f "$NAV_SAFETY_CONFIG" ]] || { echo "Missing $NAV_SAFETY_CONFIG" >&2; exit 2; }
[[ -f "$ROOT/ros2_ws/mid360_install/setup.bash" ]] || { echo 'Build the MID360 overlay first: scripts/build_mid360.sh' >&2; exit 2; }
nav_args=(task:=goal lidar:=mid360 "mode:=$NAV_MODE" "mid360_config:=$MID360_CONFIG"
          "safety_config:=$NAV_SAFETY_CONFIG" "motion_enabled:=$MOTION_ENABLED"
          "min_turn_radius_m:=${NAV_MIN_TURN_RADIUS_M:-0.4}"
          "ackermann_maneuvers:=${NAV_ACKERMANN_MANEUVERS:-false}"
          "directional_clearance:=${NAV_DIRECTIONAL_CLEARANCE:-false}"
          "goal_xy_tolerance_m:=${NAV_GOAL_XY_TOLERANCE_M:-0.08}"
          "rectangular_footprint:=$NAV_RECTANGULAR_FOOTPRINT" "gemini_obstacles:=$NAV_GEMINI_OBSTACLES"
          "runtime_gateway:=$NAV_GAMEPAD"
          "emergency_kws_required:=$([[ "$WITH_VOICE" == true ]] && echo "$VOICE_ESTOP_ENABLED" || echo false)")
if [[ -n "${NAV_SENSORS_CONFIG:-}" ]]; then
  nav_args+=("sensors_config:=$NAV_SENSORS_CONFIG")
fi
if [[ "$NAV_GEMINI_OBSTACLES" == true ]]; then
  : "${NAV_SENSORS_CONFIG:?Gemini obstacles need a measured optical mount}"
  : "${GEMINI_SERIAL:?Set the actual Gemini serial}"
  : "${GEMINI_CALIBRATION:?Set the Gemini calibration file}"
fi
if [[ "$NAV_MODE" == localization ]]; then
  [[ -f "$NAV_MAP" && -f "$NAV_CLOUD_MAP" ]] || { echo 'localization needs NAV_MAP=.yaml and NAV_CLOUD_MAP=.pcd' >&2; exit 2; }
  nav_args+=("map:=$NAV_MAP" "cloud_map:=$NAV_CLOUD_MAP")
fi
devices=()
[[ "$WITH_CHASSIS" == true ]] && devices+=("$SERIAL_PORT")
[[ "$WITH_VOICE" == true ]] && devices+=(/dev/wheeltec_mic)
for device in "${devices[@]}"; do
  for _ in {1..30}; do [[ -e "$device" ]] && break; sleep 1; done
  [[ -e "$device" ]] || { echo "Required device unavailable: $device" >&2; exit 1; }
done
mkdir -p "$ROOT/artifacts/project"
exec 7>"$ROOT/artifacts/project/robot-entry.lock"
flock -n 7 || { echo '另一整机入口已运行。' >&2; exit 1; }
exec 8>"$ROOT/artifacts/project/start.lock"
flock -n 8 || { echo '项目总入口已运行（视觉跟随与导航只能二选一）。' >&2; exit 1; }
PIDS=()
cleanup() {
  # Ignore repeated stop signals (Ctrl-C plus a supervisor's forward): an interrupted cleanup
  # would leave module process groups running without ever sending the final KILL.
  trap '' INT TERM
  trap - EXIT
  for pid in "${PIDS[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  for _ in {1..60}; do
    local alive=false
    for pid in "${PIDS[@]}"; do kill -0 "$pid" 2>/dev/null && alive=true; done
    [[ "$alive" == false ]] && break
    sleep .1
  done
  for pid in "${PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM
start_module() {
  local name="$1"; shift
  setsid "$@" >"$ROOT/artifacts/project/$name.log" 2>&1 &
  PIDS+=("$!")
  printf '启动 %-10s 日志：%s/artifacts/project/%s.log\n' "$name" "$ROOT" "$name"
}
if [[ "$WITH_CHASSIS" == true ]]; then
  start_module chassis bash "$ROOT/scripts/run_chassis_io.sh"
fi
if [[ "$NAV_GEMINI_OBSTACLES" == true ]]; then
  start_module depth env GEMINI_INPROCESS_REGISTRATION=false bash "$ROOT/scripts/run_gemini_camera.sh"
fi
start_module navigation bash "$ROOT/scripts/run_navigation.sh" "${nav_args[@]}"
if [[ "$NAV_GAMEPAD" == true ]]; then
  # Sole /chassis/cmd_vel publisher: gamepad (ROS_CONTROL) or the Nav2 adapter (NAVIGATION).
  start_module runtime bash -c 'source /opt/ros/humble/setup.bash && source "$1/install/setup.bash" &&
    exec ros2 run demo_motion nav_runtime --ros-args -p min_turn_radius_m:="$2"' _ "$ROOT" \
    "${NAV_MIN_TURN_RADIUS_M:-0.4}"
  start_module gamepad bash -c 'source /opt/ros/humble/setup.bash && source "$1/install/setup.bash" &&
    exec ros2 launch gamepad_teleop gamepad.launch.py device_id:="$2" follow_button:=3 follow_mode:=NAVIGATION reset_button:=0' \
    _ "$ROOT" "${GAMEPAD_DEVICE_ID:-0}"
fi
if [[ "$WITH_VOICE" == true ]]; then
  start_module voice bash "$ROOT/scripts/run_voice_assistant.sh" \
    voice_estop_enabled:="$VOICE_ESTOP_ENABLED" voice_control_enabled:=false \
    with_motion_adapter:=false enable_speech_action:=true
fi
if [[ "$WITH_FOXGLOVE" == true ]]; then
  start_module foxglove bash "$ROOT/scripts/run_foxglove.sh"
fi
printf '导航模式：%s，运动=%s，语音=%s，Gemini 障碍=%s，手柄=%s；Foxglove 布局 foxglove/mid360-navigation-layout.json\n' \
  "$NAV_MODE" "$MOTION_ENABLED" "$WITH_VOICE" "$NAV_GEMINI_OBSTACLES" "$NAV_GAMEPAD"
set +e
wait -n "${PIDS[@]}"
result=$?
set -e
printf '导航模块退出（%s），正在清理整组；检查 artifacts/project/ 日志。\n' "$result" >&2
exit 1
