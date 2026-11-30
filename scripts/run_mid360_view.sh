#!/usr/bin/env bash
# MID360 navigation for viewing in Foxglove: own ROS domain, motion always disabled, no chassis.
# Its motion_guard lives only in MID360_DOMAIN, so it can never reach the chassis of another
# running entry (e.g. the demo service on domain 182). Ctrl-C / SIGTERM stops both parts.
#   bash scripts/run_mid360_view.sh                    # mapping, ws://<board>:8765
#   MODE=localization bash scripts/run_mid360_view.sh map:=/abs/room.yaml cloud_map:=/abs/room.pcd
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DOMAIN="${MID360_DOMAIN:-183}"
PORT="${FOXGLOVE_PORT:-8765}"
CONFIG="${MID360_CONFIG:-$HOME/.config/roscar/mid360.yaml}"
MODE="${MODE:-mapping}"
if [[ "$DOMAIN" == "${PROTECTED_DOMAIN:-182}" ]]; then
  echo "MID360_DOMAIN=$DOMAIN is the vehicle/demo domain; use a separate domain." >&2; exit 2
fi
[[ -f "$CONFIG" ]] || { echo "Missing MID360 config $CONFIG (see docs/MID360导航接入.md)" >&2; exit 2; }
if ss -ltn 2>/dev/null | grep -q ":$PORT "; then
  echo "Port $PORT is already in use (another Foxglove bridge?); set FOXGLOVE_PORT." >&2; exit 2
fi
export ROS_DOMAIN_ID="$DOMAIN"
# Separate e-stop latch so this guard never shares state with the vehicle guard.
export XDG_STATE_HOME="${XDG_STATE_HOME_MID360:-$HOME/.local/state/roscar-mid360-view}"
mkdir -p "$XDG_STATE_HOME"
setsid bash "$ROOT/scripts/run_foxglove.sh" -p "port:=$PORT" &
BRIDGE=$!
setsid bash "$ROOT/scripts/run_navigation.sh" "mode:=$MODE" "mid360_config:=$CONFIG" "$@" motion_enabled:=false &
NAV=$!
stop() {
  trap - INT TERM EXIT
  kill -INT -- "-$NAV" "-$BRIDGE" 2>/dev/null || true
  sleep 5
  kill -KILL -- "-$NAV" "-$BRIDGE" 2>/dev/null || true
}
trap stop INT TERM EXIT
echo "MID360 view: ROS_DOMAIN_ID=$DOMAIN, Foxglove ws://<board-ip>:$PORT, layout foxglove/mid360-navigation-layout.json"
wait -n "$NAV" "$BRIDGE" || true
