#!/usr/bin/env bash
set -eo pipefail
# Keep the project launch and nav2.yaml edits made by the existing bridge in
# this container's install tree only. Never use --symlink-install here.
source /opt/ros/humble/setup.bash
source /tmp/mid360/install/setup.bash
colcon build --base-paths src --packages-up-to navigation_bringup --parallel-workers 3
cp /sim/localization.launch.py /tmp/corridor.launch.py
sed -i "s/rectangular_footprint='true'/nav_speed_mps='0.10', rectangular_footprint='true'/" /tmp/corridor.launch.py
sed 's|/sim/localization.launch.py|/tmp/corridor.launch.py|' /sim/run_nav2.sh > /tmp/roscar-nav.sh
exec bash /tmp/roscar-nav.sh
