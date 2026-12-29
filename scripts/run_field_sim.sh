#!/usr/bin/env bash
# Webots field from the saved map + the car's own navigation in a container. Never talks to the car.
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/sim_environment.sh
WEBOTS="$WEBOTS_HOME/MacOS/webots"
case "${1:-}" in
    '') smoke=false ;;
    --smoke) smoke=true ;;
    *) echo "Usage: $0 [--smoke]" >&2; exit 2 ;;
esac
OUT="$PWD/artifacts/field-sim"; NAME="${FIELD_NAME:-roscar-field}"
[[ -x "$WEBOTS" ]] || { echo "Webots not found: $WEBOTS" >&2; exit 2; }
docker image inspect roscar-navigation-test >/dev/null || { echo 'Missing image roscar-navigation-test' >&2; exit 2; }
if docker container inspect "$NAME" >/dev/null 2>&1; then echo "Already running: $NAME" >&2; exit 2; fi
.venv/bin/python -B scripts/field_sim/scene.py ${FIELD_MAP:+--map "$FIELD_MAP"}
mkdir -p "$OUT/runs"
RUN="$(date +%Y%m%d-%H%M%S)${FIELD_NAME:+-$FIELD_NAME}"
export FIELD_LOG="$OUT/runs/$RUN.jsonl" FIELD_BRIDGE_PORT="${FIELD_BRIDGE_PORT:-18773}" FIELD_PORT="${FIELD_PORT:-8790}"
build="$NAME-build:/build"
unset FIELD_SMOKE_RESULT
if $smoke; then
    # A fresh anonymous build volume is removed with this disposable container.
    build=/build
    export FIELD_SMOKE_RESULT="$OUT/runs/$RUN-smoke.json"
    WEBOTS_ARGS="--minimize --no-rendering"
fi
# The UDP profile ignores ROS_LOCALHOST_ONLY, so every simulator needs its own domain.
id=$(docker run -d --rm --name "$NAME" -p "127.0.0.1:$FIELD_BRIDGE_PORT:$FIELD_BRIDGE_PORT" -e FIELD_BRIDGE_PORT \
    -e ROS_DOMAIN_ID="$((FIELD_BRIDGE_PORT % 90 + 10))" \
    -e FIELD_SPEED -e FIELD_REVERSE -e FIELD_MAX_SPEED -e FIELD_MAX_REVERSE -e FIELD_MAX_TURN -e FIELD_REACTION -e FIELD_DECEL \
    -v "$PWD:/workspace:ro" -v "$OUT:/field:ro" -v "$build" \
    roscar-navigation-test bash /workspace/scripts/field_sim/start.sh)
docker logs -f "$id" > "$OUT/runs/$RUN-navigation.log" 2>&1 &
# Explicit removal bypasses --rm on some Docker versions. --volumes removes
# anonymous volumes only; the named interactive build cache stays available.
trap 'docker rm --force --volumes "$id" >/dev/null 2>&1 || true' EXIT
echo "Web page: http://127.0.0.1:$FIELD_PORT/   log: $FIELD_LOG"
for _ in $(seq 300); do
    grep -q 'Bridge waiting for Webots' "$OUT/runs/$RUN-navigation.log" && break
    docker container inspect "$id" >/dev/null 2>&1 || { tail -30 "$OUT/runs/$RUN-navigation.log" >&2; exit 1; }
    sleep 1
done
if ! grep -q 'Bridge waiting for Webots' "$OUT/runs/$RUN-navigation.log"; then
    tail -30 "$OUT/runs/$RUN-navigation.log" >&2
    exit 1
fi
# --batch: no pop-up may hold up the start.
# shellcheck disable=SC2086
"$WEBOTS" --batch --mode=realtime --stdout --stderr ${WEBOTS_ARGS:-} "$OUT/worlds/field.wbt"
if $smoke; then
    [[ -s "$FIELD_SMOKE_RESULT" ]] || { echo "Webots exited before the trial passed" >&2; exit 1; }
    cat "$FIELD_SMOKE_RESULT"
fi
