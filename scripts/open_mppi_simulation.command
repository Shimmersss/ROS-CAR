#!/usr/bin/env bash
# One isolated Webots trial. Leave a pre-existing Docker runtime alone.
set -euo pipefail
cd "$(dirname "$0")/.."
export PATH="/opt/homebrew/bin:/usr/local/bin:$PATH"
source scripts/sim_environment.sh
export WEBOTS_CONTROLLER=mppi WEBOTS_TRIAL=1 WEBOTS_BATCH=1
export WEBOTS_SPEED="${WEBOTS_SPEED:-dynamic}"
export WEBOTS_SCENARIO="${1:-block}"
case "$WEBOTS_SCENARIO" in empty|block|chair|crossing) ;; *) echo "Expected empty, block, chair or crossing"; exit 2;; esac
if [[ $WEBOTS_SPEED == dynamic || $WEBOTS_SCENARIO == block ]]; then
    export WEBOTS_SIMPLE_TURNS="${WEBOTS_SIMPLE_TURNS:-1}"
fi
started=false
if ! docker info >/dev/null 2>&1; then
    if ! colima status >/dev/null 2>&1; then
        colima start
        source scripts/sim_environment.sh
        started=true
    fi
fi
cleanup() {
    if [[ $started == true ]] && running=$(docker ps -q) && [[ -z $running ]]; then
        colima stop
    fi
}
trap cleanup EXIT
WEBOTS_OPEN_LIVE=1 bash scripts/run_webots.sh
