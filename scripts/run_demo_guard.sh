#!/usr/bin/env bash
# Single guard owned by the demo runtime's transient systemd unit.
set -eo pipefail
case "${1:-}" in
  camera|lidar) ;;
  *) echo 'Guard profile must be camera or lidar' >&2; exit 2 ;;
esac
[[ "$#" == 1 ]] || exit 2
source "$(dirname "${BASH_SOURCE[0]}")/demo_runtime_env.sh"
if [[ "$1" == lidar ]]; then
  exec ros2 launch navigation_bringup navigation_guard.launch.py \
    safety_config:="$NAV_SAFETY_CONFIG" motion_enabled:="$MOTION_ENABLED" \
    emergency_kws_required:="$VOICE_ESTOP_ENABLED"
fi
manual_forward=0.2
manual_reverse=0.2
if [[ "${DEMO_GAMEPAD_HIGH_GEAR:-false}" == true ]]; then
  manual_forward=0.50
  manual_reverse=0.30
fi
exec ros2 launch motion_guard follow.launch.py \
  follow_request_topic:=/demo/follow_request motion_enabled:="$MOTION_ENABLED" auto_arm:=false target_auto_recover:="$MOTION_ENABLED" \
  expected_source:=yolo target_frame:=camera_color_optical_frame radar_required:=false \
  pause_on_fall:=true fall_resume_s:=3.0 target_grace_s:=0.6 emergency_kws_required:=false \
  geometry_confirmed:="${FOLLOW_GEOMETRY_CONFIRMED:-false}" mount_calibrated:="${FOLLOW_MOUNT_CALIBRATED:-false}" \
  stopping_model_confirmed:="${FOLLOW_STOPPING_MODEL_CONFIRMED:-false}" \
  external_max_linear_mps:="$manual_forward" external_max_reverse_mps:="$manual_reverse" \
  target_distance_m:=1.3 max_linear_mps:=0.2 distance_gain:=1.0 bearing_gain:=1.6 ackermann:=true min_turn_radius_m:=0.4
