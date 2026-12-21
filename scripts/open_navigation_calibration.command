#!/bin/bash
# Open the local dashboard. This launcher never starts recording.
set -eu
cd "$(dirname "$0")/.."
mkdir -p artifacts/navigation-calibration
exec .venv/bin/python -B scripts/nav_console/calibration.py --open --domain "${ROS_DOMAIN_ID:-182}" --host "${ROSCAR_HOST:-192.168.2.172}"
