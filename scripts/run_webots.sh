#!/usr/bin/env bash
# Mac-only interactive simulation. The ROS workspace is disposable and has no device access.
set -euo pipefail
cd "$(dirname "$0")/.."
root=$PWD
sim="$root/artifacts/webots-indoor-refined-20261208"
out="$root/artifacts/webots-roscar"
webots="${WEBOTS_HOME:-$HOME/Applications/Webots.app/Contents}/MacOS/webots"
image=roscar-webots:humble
[[ -x "$webots" ]] || { echo "Missing Webots R2025a: $webots" >&2; exit 1; }
docker info >/dev/null 2>&1 || colima start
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
export WEBOTS_INITIAL_POSE='0 0 0' WEBOTS_BRIDGE_PORT=18768 WEBOTS_MINIMAP_PORT=18769
export WEBOTS_MAP_YAML="$out/map.yaml" WEBOTS_OUTPUT_DIR="$logs"
id=$(docker run --rm -d --name roscar-webots --init \
    -p 127.0.0.1:18768:18768 -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=183 \
    -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e CYCLONEDDS_URI=file:///sim/cyclonedds.xml \
    -e WEBOTS_BRIDGE_PORT -e WEBOTS_INITIAL_POSE -e WEBOTS_LOG_DIR=/runlog \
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
        "$webots" --mode=realtime --stdout --stderr "$out/worlds/roscar.wbt" >"$logs/webots.log" 2>&1
        exit
    fi
    docker inspect "$id" >/dev/null 2>&1 || break
    sleep 1
done
tail -n 20 "$logs"/*.log >&2
exit 1
