#!/usr/bin/env bash
# Save the grid map (YAML+PGM) and, while MID360 mapping runs, the map cloud (.pcd) beside it.
set -euo pipefail
if [[ $# != 1 || "$1" != /* ]]; then
  echo 'Usage: save_navigation_map.sh /absolute/output/map_name' >&2; exit 2
fi
for suffix in yaml pgm png pcd; do
  [[ ! -e "$1.$suffix" ]] || { echo "Refusing to overwrite $1.$suffix" >&2; exit 2; }
done
mkdir -p "$(dirname "$1")"
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-182}"
ros2 run nav2_map_server map_saver_cli -f "$1" --ros-args -p save_map_timeout:=10.0
if ros2 service list | grep -qx /navigation/save_cloud_map; then
  ros2 param set /cloud_map_recorder output_path "$1.pcd"
  result=$(ros2 service call /navigation/save_cloud_map std_srvs/srv/Trigger '{}')
  echo "$result"
  grep -q 'success=True' <<<"$result" || { echo 'Map cloud was NOT saved' >&2; exit 1; }
else
  echo 'No /navigation/save_cloud_map service: saved grid only (N10P or non-mapping mode).'
fi
