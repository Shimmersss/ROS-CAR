#!/usr/bin/env bash
# One on-demand heavy mode, owned and reaped as a systemd cgroup.
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/demo_runtime_env.sh"
case "${1:-}" in
  FOLLOW|PERCEPTION)
    export WITH_VOICE=false WITH_CHASSIS=false WITH_FOLLOWER=false WITH_DEMO_MOTION=false
    export WITH_CAPTURE_TASKS=false WITH_TONGUE_MODE=false WITH_RADAR=false
    export FOLLOW_AUTO_ARM=false FOLLOW_TARGET_AUTO_RECOVER=false MOTION_ENABLED=false
    exec bash "$ROOT/scripts/start_c.sh" ;;
  NAVIGATION|MAPPING)
    # Only override the child process. Never change the selected map in robot.env.
    if [[ "$1" == MAPPING ]]; then
      unset NAV_MAP NAV_CLOUD_MAP
      NAV_SAFETY_CONFIG="$NAV_SHARE/safety_estimate.yaml"
    elif [[ -f "$HOME/.config/roscar/navigation-map.json" ]]; then
      NAV_MAP="$(python3 "$ROOT/scripts/nav_console/selection.py")"
      NAV_CLOUD_MAP="${NAV_MAP%.yaml}.pcd"
    fi
    if [[ -n "${DEMO_MOTION_FASTDDS_PROFILE:-}" ]]; then
      [[ -r "$DEMO_MOTION_FASTDDS_PROFILE" ]] || { echo 'Cannot read DEMO_MOTION_FASTDDS_PROFILE' >&2; exit 2; }
      export FASTRTPS_DEFAULT_PROFILES_FILE="$DEMO_MOTION_FASTDDS_PROFILE"
    fi
    maneuvers="${NAV_ACKERMANN_MANEUVERS:-false}"
    if [[ -n "${NAV_MAP:-}" && "${NAV_CONTROLLER:-rpp}" == mppi ]]; then
      maneuvers="${NAV_ACKERMANN_MANEUVERS:-true}"
    fi
    args=(task:=goal lidar:=mid360 runtime_gateway:=true with_guard:=false
          "mid360_config:=$MID360_CONFIG" "safety_config:=$NAV_SAFETY_CONFIG"
          "min_turn_radius_m:=${NAV_MIN_TURN_RADIUS_M:-0.4}"
          "ackermann_maneuvers:=$maneuvers"
          "directional_clearance:=${NAV_DIRECTIONAL_CLEARANCE:-false}"
          "path_clearance:=${NAV_PATH_CLEARANCE:-false}"
          "goal_xy_tolerance_m:=${NAV_GOAL_XY_TOLERANCE_M:-0.08}"
          "check_progress:=${NAV_CHECK_PROGRESS:-true}"
          "rectangular_footprint:=${NAV_RECTANGULAR_FOOTPRINT:-true}")
    if [[ -n "${NAV_MAP:-}${NAV_CLOUD_MAP:-}" ]]; then
      : "${NAV_MAP:?Require NAV_MAP and NAV_CLOUD_MAP together}"
      : "${NAV_CLOUD_MAP:?Require NAV_MAP and NAV_CLOUD_MAP together}"
      if [[ "${NAV_CONTROLLER:-rpp}" == mppi ]]; then
        args+=(nav_controller:=mppi "nav_reverse_mps:=${NAV_REVERSE_MPS:-0.08}")
        cbf_mode="${NAV_CONFORMAL_CBF_MODE:-off}"
        case "$cbf_mode" in
          off) ;;
          shield_only|no_sysid|full_cbf_mppi)
            args+=("conformal_cbf_mode:=$cbf_mode")
            if [[ -n "${NAV_CONFORMAL_CBF_SAMPLES:-}" ]]; then
              args+=("conformal_cbf_samples:=$NAV_CONFORMAL_CBF_SAMPLES")
            fi
            if [[ -n "${NAV_CONFORMAL_CBF_HORIZON:-}" ]]; then
              args+=("conformal_cbf_horizon:=$NAV_CONFORMAL_CBF_HORIZON")
            fi ;;
          *)
            echo "Expected NAV_CONFORMAL_CBF_MODE in off|shield_only|no_sysid|full_cbf_mppi" >&2
            exit 2 ;;
        esac
      elif [[ "${NAV_CONTROLLER:-rpp}" != rpp ]]; then
        echo "Expected NAV_CONTROLLER=rpp or mppi" >&2
        exit 2
      fi
      if [[ "${NAV_SPEED_GEARS:-false}" == true ]]; then args+=(nav_gears:=true); fi
      args+=(mode:=localization "map:=$NAV_MAP" "cloud_map:=$NAV_CLOUD_MAP"
             "nav_speed_mps:=${NAV_SPEED_MPS:-0.0}" "resume_on_clear:=${NAV_RESUME_ON_CLEAR:-false}"
             "blocked_wait_s:=${NAV_BLOCKED_WAIT_S:-0.0}")
    else
      args+=(mode:=mapping "check_lio_pose_jump:=${NAV_MAPPING_CHECK_LIO_POSE_JUMP:-true}")
    fi
    exec bash "$ROOT/scripts/run_navigation.sh" "${args[@]}" ;;
  RELATIVE)
    exec ros2 run demo_motion relative_motion --ros-args -r /chassis/cmd_vel:=/demo/relative_request ;;
  FACE|FACE_UPLOAD|PCB|HELMET|TONGUE) kind="${1,,}" ;;
  *) echo 'Unknown module' >&2; exit 2 ;;
esac
# Capture uses native RGB only, without Pose/ReID/TensorRT/depth registration.
export GEMINI_DEPTH_ENABLED=false
bash "$ROOT/scripts/run_gemini_camera.sh" & camera_pid=$!
cleanup() { trap - EXIT INT TERM; kill -TERM "$camera_pid" "${capture_pid:-}" 2>/dev/null || true; wait 2>/dev/null || true; }
trap cleanup EXIT INT TERM
pipeline=infer
[[ "$kind" == face ]] && pipeline=collect
[[ "$kind" == face_upload ]] && { kind=face; pipeline=upload; }
ros2 launch capture_task capture_task.launch.py pipeline_mode:="$pipeline" allowed_task_type:="$kind" \
  safety_profile:=robot with_bridge:=false with_ros_api:=false \
  inference_url:="$CAPTURE_INFERENCE_URL" inference_token_file:="$CAPTURE_INFERENCE_TOKEN_FILE" \
  cloud_url:="$CAPTURE_CLOUD_URL" token_file:="$CAPTURE_TOKEN_FILE" \
  camera_profile:=gemini_rgb_tongue_v1 storage_dir:="$ROOT/artifacts/capture-task" save_images:=false & capture_pid=$!
wait -n "$camera_pid" "$capture_pid"
exit 1
