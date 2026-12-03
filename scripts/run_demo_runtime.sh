#!/usr/bin/env bash
# Boot: voice + unique chassis/guard + lightweight dispatcher. No camera or recording.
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
manual_forward=0.2
manual_reverse=0.2
if [[ "$DEMO_GAMEPAD_HIGH_GEAR" == true ]]; then
  [[ "$DEMO_GAMEPAD" == true ]] || { echo 'High gear requires DEMO_GAMEPAD=true' >&2; exit 2; }
  manual_forward=0.50
  manual_reverse=0.30
  export CHASSIS_MAX_LINEAR_MPS="$manual_forward"
fi
[[ "${GAMEPAD_DEVICE_ID:-0}" =~ ^[0-9]+$ ]] || { echo 'GAMEPAD_DEVICE_ID must be a non-negative integer' >&2; exit 2; }
PIDS=()
OPTIONAL=()  # stopped with the core, but their exit does not restart it
cleanup() {
  trap - EXIT INT TERM
  # Stop the module before core interfaces disappear. Entire unit is also BindsTo core.
  systemctl --user stop roscar-demo-module.service 2>/dev/null || true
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
start guard ros2 launch motion_guard follow.launch.py \
  follow_request_topic:=/demo/follow_request motion_enabled:=true auto_arm:=false target_auto_recover:=true \
  expected_source:=yolo target_frame:=camera_color_optical_frame radar_required:=false \
  pause_on_fall:=true fall_resume_s:=3.0 target_grace_s:=0.6 emergency_kws_required:=false \
  geometry_confirmed:="${FOLLOW_GEOMETRY_CONFIRMED:-false}" mount_calibrated:="${FOLLOW_MOUNT_CALIBRATED:-false}" \
  stopping_model_confirmed:="${FOLLOW_STOPPING_MODEL_CONFIRMED:-false}" \
  external_max_linear_mps:="$manual_forward" external_max_reverse_mps:="$manual_reverse" \
  target_distance_m:=1.3 max_linear_mps:=0.2 distance_gain:=1.0 bearing_gain:=1.6 ackermann:=true min_turn_radius_m:=0.4
start voice bash "$ROOT/scripts/run_voice_assistant.sh" with_motion_adapter:=false voice_estop_enabled:=false enable_speech_action:=true
start speech ros2 launch roscar_api speech_api.launch.py with_announcements:=true
start manager ros2 run demo_motion runtime_manager --ros-args -p project_root:="$ROOT" \
  -p manual_max_linear_mps:="$manual_forward" -p manual_max_reverse_mps:="$manual_reverse"
if [[ "$DEMO_GAMEPAD" == true ]]; then
  # Gamepad -> /robot/set_mode ROS_CONTROL + /robot/cmd_vel; LB+START to drive, B stop, BACK ESTOP.
  setsid ros2 launch gamepad_teleop gamepad.launch.py device_id:="${GAMEPAD_DEVICE_ID:-0}" \
    high_gear_enabled:="$DEMO_GAMEPAD_HIGH_GEAR" \
    >"$ROOT/artifacts/demo-runtime/gamepad.log" 2>&1 &
  OPTIONAL+=("$!")
fi
wait -n "${PIDS[@]}"
exit 1
