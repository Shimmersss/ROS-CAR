#!/usr/bin/env bash
# Boot: voice + unique chassis/guard + lightweight dispatcher (+ Foxglove bridge). No camera or recording.
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/demo_runtime_env.sh"
mkdir -p "$ROOT/artifacts/demo-runtime" "$ROOT/artifacts/project"
exec 7>"$ROOT/artifacts/project/robot-entry.lock"
flock -n 7 || { echo '另一整机入口已运行。' >&2; exit 1; }
exec 9>"$ROOT/artifacts/demo-runtime/core.lock"
flock -n 9 || { echo 'Demo runtime already running.' >&2; exit 1; }
for device in "$SERIAL_PORT" /dev/wheeltec_mic; do
  for attempt in {1..30}; do [[ -e "$device" ]] && break; sleep 1; done
  [[ -e "$device" ]] || { echo "Required device unavailable: $device" >&2; exit 1; }
done
DEMO_GAMEPAD="${DEMO_GAMEPAD:-false}"
[[ "$DEMO_GAMEPAD" == true || "$DEMO_GAMEPAD" == false ]] || { echo 'DEMO_GAMEPAD must be true/false' >&2; exit 2; }
DEMO_GAMEPAD_HIGH_GEAR="${DEMO_GAMEPAD_HIGH_GEAR:-false}"
[[ "$DEMO_GAMEPAD_HIGH_GEAR" == true || "$DEMO_GAMEPAD_HIGH_GEAR" == false ]] || { echo 'DEMO_GAMEPAD_HIGH_GEAR must be true/false' >&2; exit 2; }
if [[ "$DEMO_GAMEPAD_HIGH_GEAR" == true ]]; then
  [[ "$DEMO_GAMEPAD" == true ]] || { echo 'High gear requires DEMO_GAMEPAD=true' >&2; exit 2; }
  export CHASSIS_MAX_LINEAR_MPS=0.50
fi
if [[ "${NAV_SPEED_GEARS:-false}" == true ]]; then
  # The navigation guard still owns the limit. Do not enable manual high gear here.
  export CHASSIS_MAX_LINEAR_MPS=0.50
fi
# Foxglove bridge on port 8765 (user request 2026-12-04): view the map and click navigation
# goals. Optional: it never commands motion and its exit leaves the core running.
# Load navigation after boot, idle and disarmed (user 2026-12-23), so localization takes seconds.
DEMO_NAV_PRELOAD="${DEMO_NAV_PRELOAD:-true}"
# Point-LIO lost while standing: reload it and localize from the last pose, still disarmed.
DEMO_AUTO_RELOCALIZE="${DEMO_AUTO_RELOCALIZE:-true}"
[[ "$DEMO_AUTO_RELOCALIZE" == true || "$DEMO_AUTO_RELOCALIZE" == false ]] || { echo 'DEMO_AUTO_RELOCALIZE must be true/false' >&2; exit 2; }
[[ "$DEMO_NAV_PRELOAD" == true || "$DEMO_NAV_PRELOAD" == false ]] || { echo 'DEMO_NAV_PRELOAD must be true/false' >&2; exit 2; }
DEMO_FOXGLOVE="${DEMO_FOXGLOVE:-true}"
[[ "$DEMO_FOXGLOVE" == true || "$DEMO_FOXGLOVE" == false ]] || { echo 'DEMO_FOXGLOVE must be true/false' >&2; exit 2; }
# Gamepad takeover under the lidar guard skips scan checks (user 2026-12-21); guard reads the same value.
NAV_MANUAL_OVERRIDE="${NAV_MANUAL_OVERRIDE:-true}"
[[ "$NAV_MANUAL_OVERRIDE" == true || "$NAV_MANUAL_OVERRIDE" == false ]] || {
  echo 'NAV_MANUAL_OVERRIDE must be true/false' >&2; exit 2; }
[[ "${GAMEPAD_DEVICE_ID:-0}" =~ ^[0-9]+$ ]] || { echo 'GAMEPAD_DEVICE_ID must be a non-negative integer' >&2; exit 2; }
PIDS=()
OPTIONAL=()  # stopped with the core, but their exit does not restart it
cleanup() {
  trap - EXIT
  trap '' INT TERM
  # Stop the module before core interfaces disappear. Entire unit is also BindsTo core.
  systemctl --user stop roscar-demo-module.service roscar-demo-guard.service 2>/dev/null || true
  # Input producers go first so the runtime never loses its last stop path before them.
  for pid in "${OPTIONAL[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  for pid in "${PIDS[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  for _ in {1..30}; do
    alive=false
    for pid in "${PIDS[@]}" "${OPTIONAL[@]}"; do kill -0 "$pid" 2>/dev/null && alive=true; done
    [[ "$alive" == false ]] && break
    sleep .1
  done
  for pid in "${PIDS[@]}" "${OPTIONAL[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM
start() { local name="$1"; shift; setsid "$@" >"$ROOT/artifacts/demo-runtime/$name.log" 2>&1 & PIDS+=("$!"); }
start chassis bash "$ROOT/scripts/run_chassis_io.sh"
start voice bash "$ROOT/scripts/run_voice_assistant.sh" with_motion_adapter:=false voice_estop_enabled:=false enable_speech_action:=true
start speech ros2 launch roscar_api speech_api.launch.py with_announcements:=true
start manager ros2 run demo_motion runtime_manager --ros-args -p project_root:="$ROOT" \
  -p nav_min_turn_radius_m:="${NAV_MIN_TURN_RADIUS_M:-0.4}" \
  -p manual_override:="$NAV_MANUAL_OVERRIDE" \
  -p preload_navigation:="$DEMO_NAV_PRELOAD" -p auto_relocalize:="$DEMO_AUTO_RELOCALIZE"
if [[ "$DEMO_GAMEPAD" == true ]]; then
  # Gamepad -> /robot/set_mode ROS_CONTROL + /robot/cmd_vel; LB+START to drive, B stop, BACK ESTOP,
  # LB+A to reset a latched ESTOP/FAULT (disarmed only), hold LB+D-pad 1 s: left relocalize, right new map, up/down save.
  setsid ros2 launch gamepad_teleop gamepad.launch.py device_id:="${GAMEPAD_DEVICE_ID:-0}" \
    follow_button:=2 navigation_button:=3 reset_button:=0 save_map_axis:=7 map_action_axis:=6 estop_service:=/robot/estop \
    nav_gears:="${NAV_SPEED_GEARS:-false}" high_gear_enabled:="$DEMO_GAMEPAD_HIGH_GEAR" \
    >"$ROOT/artifacts/demo-runtime/gamepad.log" 2>&1 &
  OPTIONAL+=("$!")
fi
if [[ "$DEMO_FOXGLOVE" == true ]]; then
  # Normal priority: at nice 19 or 5 the bridge overflowed its UDP buffer on the busy Jetson, positions
  # reached the page 10 s late, and the resends also delayed navigation (measured 2026-12-24).
  setsid bash "$ROOT/scripts/run_foxglove.sh" >"$ROOT/artifacts/demo-runtime/foxglove.log" 2>&1 &
  OPTIONAL+=("$!")
fi
wait -n "${PIDS[@]}"
exit 1
