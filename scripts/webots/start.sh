#!/usr/bin/env bash
set -eo pipefail
# Keep the project launch and nav2.yaml edits made by the existing bridge in
# this container's install tree only. Never use --symlink-install here.
source /opt/ros/humble/setup.bash
source /tmp/mid360/install/setup.bash
colcon build --base-paths src --packages-up-to navigation_bringup --parallel-workers 3
if [[ ${WEBOTS_CONTROLLER:-rpp} == mppi ]]; then
    ros2 pkg prefix nav2_mppi_controller
fi
python3 - <<'PY'
import os
from pathlib import Path
import yaml

path = Path('install/navigation_bringup/share/navigation_bringup/config/nav2.yaml')
data = yaml.safe_load(path.read_text())
control = data['controller_server']['ros__parameters']
assert control['controller_frequency'] == 20.0
if os.environ.get('WEBOTS_CONTROLLER') == 'mppi':
    control['FollowPath'] = yaml.safe_load(Path('install/navigation_bringup/share/navigation_bringup/config/mppi.yaml').read_text())
    if os.environ.get('WEBOTS_SPEED') == 'dynamic':
        control['speed_limit_topic'] = '/simulation/speed_limit'
        control['FollowPath'].update(vx_max=.50, vx_min=-.30, wz_max=1., vx_std=.09, wz_std=.20,
                                     prune_distance=2.4, time_steps=60)
        control['FollowPath']['PathFollowCritic'].update(cost_weight=14., offset_from_furthest=4)
        control['progress_checker'].update(required_movement_radius=.06, movement_time_allowance=4.)
        control['FollowPath'].update(inversion_xy_tolerance=.07, inversion_yaw_tolerance=.55)
# LaserScan is projected to ground level. Allow numerical noise around z=0.
for name in ('global_costmap', 'local_costmap'):
    costmap = data[name][name]['ros__parameters']
    if name == 'local_costmap':
        # The simulator consumes published_footprint for its controller pose watchdog.
        costmap['update_frequency'] = 10.0
    if name == 'global_costmap' and os.environ['WEBOTS_PLANNING'] == 'adaptive':
        costmap['update_frequency'] = 4.0
    layer = costmap['obstacle_layer']
    layer.update(min_obstacle_height=-0.05, max_obstacle_height=1.2)
    layer['scan'].update(min_obstacle_height=-0.05, max_obstacle_height=1.2)
    # Same clearing behavior as the saved-map navigation profile.
    layer['scan']['inf_is_valid'] = True
path.write_text(yaml.safe_dump(data, sort_keys=False))
PY
cp /sim/localization.launch.py /tmp/corridor.launch.py
sed -i "s/rectangular_footprint='true'/nav_speed_mps='0.10', rectangular_footprint='true'/" /tmp/corridor.launch.py
sed 's|/sim/localization.launch.py|/tmp/corridor.launch.py|' /sim/run_nav2.sh > /tmp/roscar-nav.sh
# A crossing object can temporarily cover the padded start cell. The legacy
# benchmark exhausted its two retries in 1.4 s. Keep the map and replan at 1 Hz.
sed -e 's/number_of_retries="2"/number_of_retries="12"/' \
    -e 's/delay_msec="700"/delay_msec="1000"/' /sim/navigate.xml > /tmp/webots_retry.xml
grep -q 'number_of_retries="12"' /tmp/webots_retry.xml
sed -i 's|/sim/navigate.xml|/tmp/webots_retry.xml|' /tmp/roscar-nav.sh
if [[ $WEBOTS_PLANNING == adaptive ]]; then
    sed -i 's/RateController hz="1.0"/RateController hz="3.0"/' /tmp/webots_retry.xml
fi
if [[ $WEBOTS_SPEED == dynamic ]]; then
    if [[ ! -f /tmp/webots-overlay/local_setup.bash ]]; then
        bash /setup/build_localization.sh
    fi
    sed -i '/^source \/workspace\/ros2_ws\/install\/setup.bash/a source /tmp/webots-overlay/local_setup.bash' /tmp/roscar-nav.sh
    sed -i '/^source \/tmp\/webots-overlay\/local_setup.bash/a ros2 pkg prefix small_gicp_relocalization | grep -Fx /tmp/webots-overlay/small_gicp_relocalization' /tmp/roscar-nav.sh
fi
python3 -B /setup/configure.py
cp /tmp/roscar-nav.sh "$WEBOTS_LOG_DIR/rendered-nav.sh"
cp /tmp/webots_retry.xml "$WEBOTS_LOG_DIR/behavior.xml"
cp install/navigation_bringup/share/navigation_bringup/config/nav2.yaml "$WEBOTS_LOG_DIR/base-nav2.yaml"
exec bash /tmp/roscar-nav.sh
