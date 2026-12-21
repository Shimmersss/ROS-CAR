#!/usr/bin/env bash
# On the Jetson: relocalize at a pose the operator asserts, e.g.
#   bash scripts/relocalize_at.sh 4.72 7.05 -85
# x/y in metres and yaw in degrees, all in the selected navigation map's map frame.
# It skips only the global search. Fresh small_gicp registration must still confirm the pose,
# the car must be stationary and disarmed, and success never grants motion authority.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
[[ $# -eq 3 ]] || { echo "usage: $0 X_M Y_M YAW_DEG" >&2; exit 2; }
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-182}"
set +u
source /opt/ros/humble/setup.bash
source "$ROOT/install/setup.bash"
python3 -c 'from navigation_bringup.global_relocalize import OPERATOR_POSE_TOPIC' 2>/dev/null \
  || { echo 'installed navigation_bringup has no operator pose support; deploy it first' >&2; exit 2; }
python3 - "$@" <<'EOF' &
import math, sys, time
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from navigation_bringup.global_relocalize import OPERATOR_POSE_TOPIC
x, y, yaw = (float(v) for v in sys.argv[1:4])
yaw = math.radians(yaw)
rclpy.init()
node = rclpy.create_node('operator_pose_once')
pub = node.create_publisher(PoseStamped, OPERATOR_POSE_TOPIC,
                            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
m = PoseStamped()
m.header.frame_id = 'map'
m.header.stamp = node.get_clock().now().to_msg()
m.pose.position.x, m.pose.position.y = x, y
m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
pub.publish(m)
end = time.monotonic()+150.
try:
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.2)
except Exception:
    pass
EOF
holder=$!
trap 'kill $holder 2>/dev/null || true' EXIT
sleep 2
result="$(timeout 150 ros2 service call /robot/relocalize std_srvs/srv/Trigger '{}' 2>&1 | grep -o 'success=[A-Za-z]*, message=[^)]*' || true)"
echo "${result:-no reply from /robot/relocalize}"
grep -a stationary_global_localization "$ROOT/artifacts/demo-runtime/manager.log" 2>/dev/null | tail -3 || true
[[ "$result" == success=True* ]]
