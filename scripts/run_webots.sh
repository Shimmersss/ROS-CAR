#!/usr/bin/env bash
# Mac-only interactive simulation. The ROS workspace is disposable and has no device access.
set -euo pipefail
cd "$(dirname "$0")/.."
root=$PWD
source scripts/sim_environment.sh
export WEBOTS_CONTROLLER="${WEBOTS_CONTROLLER:-rpp}"
case "$WEBOTS_CONTROLLER" in rpp|mppi) ;; *) echo 'Expected rpp or mppi' >&2; exit 2;; esac
export WEBOTS_PLANNING="${WEBOTS_PLANNING:-adaptive}"
case "$WEBOTS_PLANNING" in baseline|adaptive) ;; *) echo 'Expected baseline or adaptive' >&2; exit 2;; esac
export WEBOTS_SPEED="${WEBOTS_SPEED:-fixed}"
case "$WEBOTS_SPEED:$WEBOTS_CONTROLLER:$WEBOTS_PLANNING" in
    fixed:*|dynamic:mppi:adaptive) ;;
    *) echo "Dynamic cruise requires MPPI with adaptive planning" >&2; exit 2;;
esac
sim="$root/simulation/webots"
out="$root/artifacts/webots-roscar"
webots="$WEBOTS_HOME/MacOS/webots"
image=roscar-webots:humble
[[ -x "$webots" ]] || { echo "Missing Webots R2025a: $webots" >&2; exit 1; }
if ! docker info >/dev/null 2>&1; then
    colima start
    source scripts/sim_environment.sh
fi
docker image inspect "$image" >/dev/null 2>&1 || {
    echo 'Missing roscar-webots:humble. Run scripts/webots/prepare.sh first.' >&2
    exit 1
}
if docker container inspect roscar-webots >/dev/null 2>&1; then
    echo 'Already running: http://127.0.0.1:18769/' >&2
    exit 1
fi
.venv/bin/python -B scripts/webots/scene.py
logs=$(mktemp -d "$out/$(date +%Y%m%d-%H%M%S)-XXXXXX")
echo "Logs: $logs"
if ! curl -fs --max-time 1 http://127.0.0.1:18770/identity | grep -qx '"roscar-webots-watch-v1"'; then
    nohup .venv/bin/python -B scripts/webots/watch.py </dev/null > "$logs/watch.log" 2>&1 &
    for ((n=0; n<30; n++)); do
        if curl -fs --max-time 1 http://127.0.0.1:18770/identity | grep -qx '"roscar-webots-watch-v1"'; then break; fi
        sleep .1
    done
    if [[ $n == 30 ]]; then cat "$logs/watch.log" >&2; exit 1; fi
fi
echo 'Live: http://127.0.0.1:18770/live'
if [[ ${WEBOTS_OPEN_LIVE:-0} == 1 ]]; then open http://127.0.0.1:18770/live; fi
cp "$out/vehicle.json" "$logs/"
echo "${WEBOTS_SIMPLE_TURNS:-0}" > "$logs/simple-turns.txt"
echo "$WEBOTS_SPEED" > "$logs/speed.txt"
echo "$WEBOTS_PLANNING" > "$logs/planning.txt"
printf '%s %s\n' "$WEBOTS_CONTROLLER" "${WEBOTS_SCENARIO:-empty}" > "$logs/trial.txt"
export WEBOTS_INITIAL_POSE='0 0 0' WEBOTS_BRIDGE_PORT=18768 WEBOTS_MINIMAP_PORT=18769
export WEBOTS_MAP_YAML="$out/map.yaml" WEBOTS_OUTPUT_DIR="$logs"
overlay=()
if [[ -n ${WEBOTS_LOCALIZATION_OVERLAY:-} ]]; then
    [[ -f "$WEBOTS_LOCALIZATION_OVERLAY/local_setup.bash" ]] || exit 2
    overlay=(-v "$WEBOTS_LOCALIZATION_OVERLAY:/tmp/webots-overlay:ro")
fi
id=$(docker run ${overlay[@]+"${overlay[@]}"} --rm -d --name roscar-webots --init \
    -p 127.0.0.1:18768:18768 -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=183 \
    -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e CYCLONEDDS_URI=file:///sim/cyclonedds.xml \
    -e WEBOTS_SPEED -e WEBOTS_SIMPLE_TURNS -e WEBOTS_PLANNING -e WEBOTS_CONTROLLER -e WEBOTS_BRIDGE_PORT -e WEBOTS_INITIAL_POSE -e WEBOTS_LOG_DIR=/runlog \
    -e WEBOTS_MAP_FILE=/scene/map.yaml -e WEBOTS_REFERENCE_PCD=/scene/scene.pcd \
    -v "$root/ros2_ws/src:/workspace/ros2_ws/src:ro" -v "$sim:/sim:ro" \
    -v "$out:/scene:ro" -v "$logs:/runlog" -v "$root/scripts/webots:/setup:ro" \
    "$image" bash -c 'exec bash /setup/start.sh > /runlog/start.log 2>&1')
# shellcheck disable=SC2329
cleanup() {
    docker stop -t 4 "$id" >/dev/null 2>&1 || true
}
trap cleanup EXIT
for ((i=0; i<240; i++)); do
    if grep -qs 'Listening for the Webots' "$logs/webots-bridge.log"; then
        echo 'Map: http://127.0.0.1:18769/'
        args=(--mode=realtime)
        if [[ ${WEBOTS_BATCH:-0} == 1 ]]; then args+=(--batch --minimize --no-rendering); fi
        "$webots" "${args[@]}" --stdout --stderr "$out/worlds/roscar.wbt" >"$logs/webots.log" 2>&1
        if [[ ${WEBOTS_TRIAL:-0} == 1 ]]; then
            .venv/bin/python -B scripts/webots/archive_live.py "$logs"
            if [[ $WEBOTS_CONTROLLER == mppi ]]; then
                grep -q 'Configured MPPI Controller: FollowPath' "$logs/webots-nav2.log"
                grep -q '"optimal": \[\[' "$logs/display.jsonl"
            fi
            .venv/bin/python -B scripts/webots/metrics.py "$logs" | tee "$logs/metrics.json"
            .venv/bin/python - "$logs/goal-01.json" <<'PY'
import json
import sys
from pathlib import Path

with open(sys.argv[1]) as f:
    r = json.load(f)
metrics = json.loads(Path(sys.argv[1]).with_name("metrics.json").read_text())
if (metrics.get('crossing_clearance_m', 1.) <= 0 or r['status'] != 4 or r['wall_contact_samples'] or not r['error_m'] <= .1
        or not r['final_second_max_speed_mps'] <= .01):
    sys.exit(1)
PY
        fi
        exit 0
    fi
    docker inspect "$id" >/dev/null 2>&1 || break
    sleep 1
done
tail -n 20 "$logs"/*.log >&2
exit 1
