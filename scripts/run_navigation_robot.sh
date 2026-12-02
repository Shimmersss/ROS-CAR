#!/usr/bin/env bash
# Robot "navigation" mode: chassis + MID360 goal navigation (+ voice stop, + Foxglove).
# No camera, perception or follower runs here. It takes the same lock as start_project.sh,
# so visual following and navigation can never run at the same time.
# Motion: MOTION_ENABLED=true plus explicit /control/set_mode EXTERNAL and /control/authorize;
# nothing is armed automatically.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-182}" ROS_LOCALHOST_ONLY=0 ROSCAR_WS="$ROOT/ros2_ws"
export SERIAL_PORT="${SERIAL_PORT:-/dev/wheeltec_controller}" CAR_MODE="${CAR_MODE:-mini_akm}"
MOTION_ENABLED="${MOTION_ENABLED:-false}"
WITH_VOICE="${WITH_VOICE:-true}"
WITH_FOXGLOVE="${WITH_FOXGLOVE:-true}"
VOICE_ESTOP_ENABLED="${VOICE_ESTOP_ENABLED:-false}"
MID360_CONFIG="${MID360_CONFIG:-$HOME/.config/roscar/mid360.yaml}"
NAV_SAFETY_CONFIG="${NAV_SAFETY_CONFIG:-$ROOT/install/motion_guard/share/motion_guard/config/safety.yaml}"
NAV_MAP="${NAV_MAP:-}" NAV_CLOUD_MAP="${NAV_CLOUD_MAP:-}"
NAV_MODE="${NAV_MODE:-$([[ -n "$NAV_MAP" ]] && echo localization || echo mapping)}"
for value in "$MOTION_ENABLED" "$WITH_VOICE" "$WITH_FOXGLOVE" "$VOICE_ESTOP_ENABLED"; do
  [[ "$value" == true || "$value" == false ]] || { echo "Boolean switches must be true/false: $value" >&2; exit 2; }
done
[[ "$NAV_MODE" == mapping || "$NAV_MODE" == localization ]] || { echo 'NAV_MODE must be mapping or localization' >&2; exit 2; }
[[ -f "$MID360_CONFIG" ]] || { echo "Missing $MID360_CONFIG (see docs/MID360导航接入.md)" >&2; exit 2; }
[[ -f "$NAV_SAFETY_CONFIG" ]] || { echo "Missing $NAV_SAFETY_CONFIG" >&2; exit 2; }
[[ -f "$ROOT/ros2_ws/mid360_install/setup.bash" ]] || { echo 'Build the MID360 overlay first: scripts/build_mid360.sh' >&2; exit 2; }
nav_args=(task:=goal lidar:=mid360 "mode:=$NAV_MODE" "mid360_config:=$MID360_CONFIG"
          "safety_config:=$NAV_SAFETY_CONFIG" "motion_enabled:=$MOTION_ENABLED"
          "emergency_kws_required:=$([[ "$WITH_VOICE" == true ]] && echo "$VOICE_ESTOP_ENABLED" || echo false)")
if [[ "$NAV_MODE" == localization ]]; then
  [[ -f "$NAV_MAP" && -f "$NAV_CLOUD_MAP" ]] || { echo 'localization needs NAV_MAP=.yaml and NAV_CLOUD_MAP=.pcd' >&2; exit 2; }
  nav_args+=("map:=$NAV_MAP" "cloud_map:=$NAV_CLOUD_MAP")
fi
devices=("$SERIAL_PORT"); [[ "$WITH_VOICE" == true ]] && devices+=(/dev/wheeltec_mic)
for device in "${devices[@]}"; do
  for _ in {1..30}; do [[ -e "$device" ]] && break; sleep 1; done
  [[ -e "$device" ]] || { echo "Required device unavailable: $device" >&2; exit 1; }
done
mkdir -p "$ROOT/artifacts/project"
exec 8>"$ROOT/artifacts/project/start.lock"
flock -n 8 || { echo '项目总入口已运行（视觉跟随与导航只能二选一）。' >&2; exit 1; }
PIDS=()
cleanup() {
  trap - EXIT INT TERM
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
start_module chassis bash "$ROOT/scripts/run_chassis_io.sh"
start_module navigation bash "$ROOT/scripts/run_navigation.sh" "${nav_args[@]}"
if [[ "$WITH_VOICE" == true ]]; then
  start_module voice bash "$ROOT/scripts/run_voice_assistant.sh" \
    voice_estop_enabled:="$VOICE_ESTOP_ENABLED" enable_speech_action:=true
fi
if [[ "$WITH_FOXGLOVE" == true ]]; then
  start_module foxglove bash "$ROOT/scripts/run_foxglove.sh"
fi
printf '导航模式（无相机）：%s，运动=%s，语音=%s；Foxglove 布局 foxglove/mid360-navigation-layout.json\n' \
  "$NAV_MODE" "$MOTION_ENABLED" "$WITH_VOICE"
set +e
wait -n "${PIDS[@]}"
result=$?
set -e
printf '导航模块退出（%s），正在清理整组；检查 artifacts/project/ 日志。\n' "$result" >&2
exit 1
