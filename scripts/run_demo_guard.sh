#!/usr/bin/env bash
# Single guard owned by the demo runtime's transient systemd unit.
set -eo pipefail
case "${1:-}" in
  camera|lidar|mapping) ;;
  *) echo 'Guard profile must be camera, lidar or mapping' >&2; exit 2 ;;
esac
[[ "$#" == 1 ]] || exit 2
source "$(dirname "${BASH_SOURCE[0]}")/demo_runtime_env.sh"
if [[ -n "${DEMO_MOTION_FASTDDS_PROFILE:-}" ]]; then
  [[ -r "$DEMO_MOTION_FASTDDS_PROFILE" ]] || { echo 'Cannot read DEMO_MOTION_FASTDDS_PROFILE' >&2; exit 2; }
  export FASTRTPS_DEFAULT_PROFILES_FILE="$DEMO_MOTION_FASTDDS_PROFILE"
fi
# Late or missing data stops the car but keeps the authorization, and motion continues when the data
# is back. ESTOP, B and a second /cmd_vel publisher still need an explicit action; user 2026-12-23.
auto_resume="${DEMO_AUTO_RESUME:-true}"
[[ "$auto_resume" == true || "$auto_resume" == false ]] || {
  echo 'DEMO_AUTO_RESUME must be true/false' >&2; exit 2; }
mapping_zero_handoff=false
mapping_high_gear=false
path_clearance=false
if [[ "$1" == mapping ]]; then
  mapping_zero_handoff=true
  mapping_high_gear="${DEMO_GAMEPAD_HIGH_GEAR:-false}"
  unset NAV_MAP NAV_CLOUD_MAP
  NAV_SAFETY_CONFIG="$NAV_SHARE/safety_estimate.yaml"
fi
if [[ "$1" == lidar ]]; then
  # A stationary zero command may hold or take authority beside a nearby obstacle, so the
  # gamepad can take over and back out. Motion into the body envelope or the requested
  # direction is still blocked. Needs directional clearance (wheel feedback); user 2026-12-21.
  mapping_zero_handoff="${NAV_ZERO_HANDOFF:-true}"
  [[ "$mapping_zero_handoff" == true || "$mapping_zero_handoff" == false ]] || {
    echo 'NAV_ZERO_HANDOFF must be true/false' >&2; exit 2; }
  # Check the body along the path it will really take, not a box for the maximum speed and
  # steering (that box needs a 1 m wide corridor even at 0.20 m/s); user 2026-12-22. The safety
  # profile must give directional_rear_axle_x_m, otherwise the guard refuses to start.
  path_clearance="${NAV_PATH_CLEARANCE:-false}"
  [[ "$path_clearance" == true || "$path_clearance" == false ]] || {
    echo 'NAV_PATH_CLEARANCE must be true/false' >&2; exit 2; }
fi
if [[ "$1" == lidar || "$1" == mapping ]]; then
  # Gamepad takeover is not stopped by the lidar: commands the runtime forwards from the gamepad
  # skip every scan check. ESTOP, LB deadman, input age and speed limits still apply; user 2026-12-21.
  manual_override="${NAV_MANUAL_OVERRIDE:-true}"
  [[ "$manual_override" == true || "$manual_override" == false ]] || {
    echo 'NAV_MANUAL_OVERRIDE must be true/false' >&2; exit 2; }
  ignore_near_returns=false
  ignore_scan_age=false
  ignore_scan_timeout=false
  resume_on_clear=false
  if [[ -z "${NAV_MAP:-}${NAV_CLOUD_MAP:-}" ]]; then
    ignore_near_returns="${NAV_MAPPING_IGNORE_NEAR_RETURNS:-false}"
    ignore_scan_age="${NAV_MAPPING_IGNORE_SCAN_AGE:-false}"
    ignore_scan_timeout="${NAV_MAPPING_IGNORE_SCAN_TIMEOUT:-false}"
  else
    resume_on_clear="${NAV_RESUME_ON_CLEAR:-false}"
  fi
  exec ros2 launch navigation_bringup navigation_guard.launch.py \
    safety_config:="$NAV_SAFETY_CONFIG" motion_enabled:="$MOTION_ENABLED" \
    directional_clearance:="${NAV_DIRECTIONAL_CLEARANCE:-false}" \
    resume_on_clear:="$resume_on_clear" \
    mapping_zero_handoff:="$mapping_zero_handoff" \
    manual_override:="$manual_override" \
    auto_resume:="$auto_resume" \
    path_clearance:="$path_clearance" \
    mapping_high_gear:="$mapping_high_gear" \
    ignore_near_returns:="$ignore_near_returns" \
    ignore_scan_age:="$ignore_scan_age" \
    ignore_scan_timeout:="$ignore_scan_timeout" \
    emergency_kws_required:="$VOICE_ESTOP_ENABLED"
fi
manual_forward=0.2
manual_reverse=0.2
if [[ "${DEMO_GAMEPAD_HIGH_GEAR:-false}" == true ]]; then
  manual_forward=0.50
  manual_reverse=0.30
fi
exec ros2 launch motion_guard follow.launch.py \
  follow_request_topic:=/demo/follow_request motion_enabled:="$MOTION_ENABLED" auto_arm:=false auto_resume:="$auto_resume" target_auto_recover:="$MOTION_ENABLED" \
  expected_source:=yolo target_frame:=camera_color_optical_frame radar_required:=false \
  pause_on_fall:=true fall_resume_s:=3.0 target_grace_s:=0.6 emergency_kws_required:=false \
  geometry_confirmed:="${FOLLOW_GEOMETRY_CONFIRMED:-false}" mount_calibrated:="${FOLLOW_MOUNT_CALIBRATED:-false}" \
  stopping_model_confirmed:="${FOLLOW_STOPPING_MODEL_CONFIRMED:-false}" \
  external_max_linear_mps:="$manual_forward" external_max_reverse_mps:="$manual_reverse" \
  target_distance_m:=1.3 max_linear_mps:=0.2 distance_gain:=1.0 bearing_gain:=1.6 ackermann:=true min_turn_radius_m:=0.4
