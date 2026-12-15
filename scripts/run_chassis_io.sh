#!/usr/bin/env bash
# Chassis telemetry only; this entry launches no follower or cmd_vel publisher.
set -eo pipefail
[[ -n "${SERIAL_PORT:-}" && -n "${CAR_MODE:-}" ]] || { echo '缺少 SERIAL_PORT 或 CAR_MODE' >&2; exit 2; }
# Manufacturer IP announcements use the same tty and frame layout as motion.
# Never start alongside that writer, even when ROS motion is disabled.
if [[ -x "$HOME/ip_serial_sender" ]] || systemctl is-active --quiet ip_serial_sender.service ||
   systemctl is-enabled --quiet ip_serial_sender.service; then
  echo "Refusing chassis startup: isolate ip_serial_sender and disable its service first." >&2
  exit 1
fi
if ! command -v fuser >/dev/null || [[ ! -c "$SERIAL_PORT" ]] || fuser -s "$SERIAL_PORT"; then
  echo "Chassis tty missing, busy or ownership check unavailable." >&2
  exit 1
fi
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$ROOT/ros2_ws/chassis_install/setup.bash"
set -u
exec ros2 run turn_on_wheeltec_robot wheeltec_robot_node --ros-args \
  -p usart_port_name:="$SERIAL_PORT" \
  -p serial_baud_rate:="${SERIAL_BAUD_RATE:-115200}" \
  -p car_mode:="$CAR_MODE" \
  -p command_timeout_s:=0.5 -p feedback_timeout_s:=0.5 \
  -p accept_velocity_commands:="${MOTION_ENABLED:-false}" \
  -p serial_tx_trace:="${CHASSIS_SERIAL_TX_TRACE:-false}" \
  -p max_linear_mps:="${CHASSIS_MAX_LINEAR_MPS:-0.2}" -p max_angular_rps:=0.5
