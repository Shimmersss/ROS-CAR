#!/usr/bin/env bash
# On the Jetson: relocalize at a pose the operator asserts, e.g.
#   bash scripts/relocalize_at.sh 4.72 7.05 -85
# x/y in metres and yaw in degrees, all in the selected navigation map's map frame.
# It skips only the global search. Fresh small_gicp registration must still confirm the pose,
# the car must be stationary and disarmed, and success never grants motion authority.
# The runtime holds the pose before the request starts, so losing this shell cannot lose it.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
[[ $# -eq 3 ]] || { echo "usage: $0 X_M Y_M YAW_DEG" >&2; exit 2; }
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-182}"
set +u
source /opt/ros/humble/setup.bash
source "$ROOT/install/setup.bash"
status=0
python3 - "$@" <<'PY' || status=$?
import json, math, sys, time
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger
x, y, yaw = (float(v) for v in sys.argv[1:4])
if not all(map(math.isfinite, (x, y, yaw))):
    sys.exit('X, Y and YAW must be finite')
yaw = math.radians(yaw)
rclpy.init()
node = rclpy.create_node('operator_pose_once')
state = {}
node.create_subscription(String, '/robot/state', lambda m: state.update(json.loads(m.data)), 1)
client = node.create_client(Trigger, '/robot/relocalize')
pub = node.create_publisher(PoseStamped, '/navigation/operator_pose',
                            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))


def wait(condition, seconds, reason):
    end = time.monotonic()+seconds
    while not condition():
        if time.monotonic() >= end:
            sys.exit(reason)
        rclpy.spin_once(node, timeout_sec=.1)


wait(lambda: state and client.service_is_ready(), 10., 'no demo runtime on this ROS domain')
if 'operator_pose' not in state:
    sys.exit('the running runtime has no operator pose support; deploy it first')
m = PoseStamped()
m.header.frame_id = 'map'
m.header.stamp = node.get_clock().now().to_msg()
m.pose.position.x, m.pose.position.y = x, y
m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
pub.publish(m)
stamp = m.header.stamp.sec*10**9+m.header.stamp.nanosec
wait(lambda: state.get('operator_pose') == stamp, 5., 'operator_pose_not_received')
future = client.call_async(Trigger.Request())
wait(future.done, 180., 'no reply from /robot/relocalize')
result = future.result()
print(f'success={result.success}, message={result.message!r}')
sys.exit(0 if result.success else 1)
PY
grep -a stationary_global_localization "$ROOT/artifacts/demo-runtime/manager.log" 2>/dev/null | tail -3 || true
exit "$status"
