#!/usr/bin/env bash
set -eo pipefail
for pkg in ros-humble-tf2 ros-humble-tf2-ros; do
    version="$(dpkg-query -W -f='${Version}' "$pkg" 2>/dev/null)" || version=0
    if ! dpkg --compare-versions "$version" ge 0.25.24; then
        echo "$pkg $version can deadlock Nav2 while waiting for scan transforms. Update it to 0.25.24 or later." >&2
        exit 1
    fi
done
source /opt/ros/humble/setup.bash
source /tmp/mid360/install/setup.bash
source /workspace/ros2_ws/install/setup.bash
if [[ $WEBOTS_SPEED == dynamic ]]; then
    source /tmp/webots-overlay/local_setup.bash
    ros2 pkg prefix small_gicp_relocalization | grep -Fx /tmp/webots-overlay/small_gicp_relocalization
fi
export WEBOTS_CONFIG_DIR="${WEBOTS_CONFIG_DIR:-/tmp}"
export WEBOTS_BT="$WEBOTS_CONFIG_DIR/webots_navigate.xml"
log_dir="$WEBOTS_LOG_DIR"
mkdir -p "$WEBOTS_CONFIG_DIR" "$log_dir"
share="$(ros2 pkg prefix navigation_bringup)/share/navigation_bringup"

# Verify the fast Livox serializer against the actual Humble message support.
(cd /sim && PYTHONDONTWRITEBYTECODE=1 python3 - <<'PY'
import numpy as np
from livox_ros_driver2.msg import CustomMsg
from rclpy.serialization import deserialize_message
from ros_sensors import livox_cdr, ros_stamp

xyz = np.array([[1.,2.,3.],[-4.,5.,6.]], dtype='<f4')
stamp = ros_stamp(2.321)
packet = livox_cdr(stamp,xyz)
msg = deserialize_message(packet, CustomMsg)
assert msg.header.frame_id == 'mid360' and msg.header.stamp == stamp
assert msg.timebase == 2321000000 and msg.point_num == 2 and len(msg.points) == 2
assert np.array_equal(xyz, [(p.x,p.y,p.z) for p in msg.points])
print('ROS serializer verified using Humble middleware.')
PY
)

python3 - "$share" "${WEBOTS_INITIAL_POSE:-0 0 0}" <<'PY'
import math
import os
from pathlib import Path
import re
import sys
import yaml

root = Path(sys.argv[1])
path = root/'config/nav2.yaml'
params = yaml.safe_load(path.read_text())
controller = params['controller_server']['ros__parameters']
map_file = Path(os.environ['WEBOTS_MAP_FILE'])
controller['goal_checker']['xy_goal_tolerance'] = .06
controller['failure_tolerance'] = .7
controller['FollowPath'].update(min_lookahead_dist=.26, lookahead_time=1.5, allow_reversing=True)
params['bt_navigator']['ros__parameters']['default_server_timeout'] = 300
local_map = params['local_costmap']['local_costmap']['ros__parameters']
local_map.update(global_frame='map', plugins=['static_layer', 'obstacle_layer', 'inflation_layer'])
planner = params['planner_server']['ros__parameters']['GridBased']
planner.update(tolerance=.05, motion_model_for_search='REEDS_SHEPP', reverse_penalty=2.0,
               change_penalty=.15, cost_penalty=3.0, smooth_path=False)
params['global_costmap']['global_costmap']['ros__parameters']['resolution'] = yaml.safe_load(map_file.read_text())['resolution']
params['map_server']['ros__parameters']['yaml_filename'] = str(map_file)

def use_sim_time(mapping):
    for key, value in mapping.items():
        if key == 'ros__parameters':
            value['use_sim_time'] = True
        elif isinstance(value, dict):
            use_sim_time(value)

use_sim_time(params)
path.write_text(yaml.safe_dump(params, sort_keys=False))

path = root/'launch/navigation.launch.py'
text = path.read_text()
x, y, yaw = (float(value) for value in sys.argv[2].split())
assert all(math.isfinite(value) for value in (x, y, yaw))
seed = [x + .03, y - .03, 0., 0., 0., yaw - .02]
text, replacements = re.subn(r"'init_pose':\s*\[[^\]]+\](?:\*6)?",
                             f"'init_pose':{seed}", text)
assert replacements == 1
# The simulated car has its rear axle as its origin. Its modeled collision
# extents are about [-.034, .239] x [-.097, .097] m with its steering sweep.
# Leave room for stopping and tracking error around the actual model.
original_footprint = "c['footprint']=str([[x,y],[x,-y],[-x,-y],[-x,y]])"
sim_footprint = "c['footprint']=str([[.32,.15],[.32,-.15],[-.08,-.15],[-.08,.15]])"
if original_footprint in text:
    text = text.replace(original_footprint, sim_footprint)
else:
    assert sim_footprint in text
path.write_text(text)

config = yaml.safe_load((root/'config/mid360_estimate.yaml').read_text())
config['mount'].update(xyz=[.031657,0.,.224981], rpy=[0.,0.,-1.5707963267948966])
config_dir = Path(os.environ['WEBOTS_CONFIG_DIR'])
(config_dir/'webots_mid360.yaml').write_text(yaml.safe_dump(config,sort_keys=False))

lio = yaml.safe_load((root/'config/point_lio_mid360.yaml').read_text())
p = lio['/**']['ros__parameters']
p.update(point_filter_num=2)
p['preprocess']['blind'] = .35
p['mapping'].update(imu_time_inte=.008,lidar_time_inte=.096)
(config_dir/'webots_point_lio.yaml').write_text(yaml.safe_dump(lio,sort_keys=False))
PY
cp /tmp/webots_retry.xml "$WEBOTS_BT"
ros2 launch /sim/localization.launch.py >"$log_dir/webots-nav2.log" 2>&1 &
nav=$!
cleanup_nav2() {
    kill -TERM "$nav" 2>/dev/null || true
    wait "$nav" || true
}
trap cleanup_nav2 EXIT
PYTHONPATH=/setup:/sim:$PYTHONPATH PYTHONDONTWRITEBYTECODE=1 python3 -u /sim/nav_bridge.py > "$log_dir/webots-bridge.log" 2>&1
