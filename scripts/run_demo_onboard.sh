#!/usr/bin/env bash
# Demo boot is on demand; voice and chassis remain resident, motion starts on ROS call.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
case "${ROBOT_MODE:-demo}" in
  demo) exec bash "$ROOT/scripts/run_demo_runtime.sh" "$@" ;;
  follow) exec bash "$ROOT/scripts/run_robot_onboard.sh" "$@" ;;
  navigation)
    export MOTION_ENABLED="${NAV_MOTION_ENABLED:-false}"
    exec bash "$ROOT/scripts/run_robot_onboard.sh" "$@" ;;
  *) echo 'ROBOT_MODE must be demo, follow, or navigation' >&2; exit 2 ;;
esac
