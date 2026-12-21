"""One-shot search for the disarmed Demo runtime. No velocity or goal interfaces."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String, Header
from tf2_ros import Buffer, TransformListener, TransformException

from .global_match import first_clear_match, load_map, match, rotation
from .localization_health import LOCALIZATION_TOPIC
from .mid360_core import parse_pointcloud2_cdr


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def stamp(t):
    return t.sec*10**9+t.nanosec


# A pose the operator asserts for the vehicle. It replaces the global search only; fresh
# registration must still confirm it before the runtime accepts the localization.
OPERATOR_POSE_TOPIC = '/navigation/operator_pose'
OPERATOR_POSE_MAX_AGE_NS = 600*10**9
NAV_READY_TIMEOUT_S = 45.
# A dragged operator pose is only a seed and is often 0.3-0.5 m off; small_gicp must still converge
# from it and pass its own fitness gate. Global search candidates keep the tight check.
OPERATOR_TOLERANCE = (1.0, math.radians(20.))
SEARCH_TOLERANCE = (.35, math.radians(6.))


class Search(Node):
    def __init__(self, generation):
        super().__init__('stationary_global_localization')
        self.generation = generation
        self.clouds = deque(maxlen=8)
        self.states = {}
        self.odom = None
        self.hint = None
        self.seed_ns = self.last_fix = self.fixes = 0
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.seed = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.create_subscription(PointCloud2, '/navigation/lio_cloud', self.cloud, 2, raw=True)
        self.create_subscription(Odometry, '/navigation/lio_odom', self.odometry, 1)
        self.create_subscription(Header, LOCALIZATION_TOPIC, self.health, 10)
        # Latched so the operator may send it before calling /robot/relocalize.
        self.create_subscription(PoseStamped, OPERATOR_POSE_TOPIC, self.on_hint,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for topic in ('/robot/state', '/control/state', '/navigation/state'):
            self.create_subscription(String, topic, lambda m, key=topic: self.state(key, m), 1)

    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def state(self, key, msg):
        value = json.loads(msg.data)
        self.states[key] = time.monotonic(), value

    def current(self, key):
        at, value = self.states.get(key, (0., {}))
        return value if time.monotonic()-at < .45 and self.count_publishers(key) == 1 else {}

    def permitted(self):
        r, c = self.current('/robot/state'), self.current('/control/state')
        return (r.get('generation') == self.generation and r.get('phase') == 'RELOCALIZING'
                and r.get('mode') == 'IDLE' and r.get('module') == 'NAVIGATION'
                and r.get('source') == 'none' and r.get('authority_epoch') is None
                and c.get('command_mode') == 'IDLE' and c.get('authority_state') == 'DISARMED')

    def odometry(self, m):
        if m.header.frame_id == 'odom' and m.child_frame_id == 'base_footprint':
            p = m.pose.pose
            self.odom = stamp(m.header.stamp), np.array([p.position.x, p.position.y]), yaw(p.orientation)

    def cloud(self, raw):
        t, frame, points, _ = parse_pointcloud2_cdr(raw)
        if (frame == 'odom' and 0 <= self.now_ns()*1e-9-t < .6 and len(points)
                and (not self.clouds or t > self.clouds[-1][0])):
            self.clouds.append((t, points))

    def on_hint(self, m):
        p = m.pose
        self.hint = (stamp(m.header.stamp), m.header.frame_id, p.position.x, p.position.y, yaw(p.orientation))

    def operator_hint(self):
        """Operator map pose (x, y, yaw) of base_footprint, or None when absent, stale or malformed."""
        if self.hint is None:
            return None
        t, frame, x, y, heading = self.hint
        if (frame != 'map' or not 0 <= self.now_ns()-t <= OPERATOR_POSE_MAX_AGE_NS
                or not all(math.isfinite(v) for v in (x, y, heading))):
            self.get_logger().warning('ignoring stale or invalid operator pose')
            return None
        return x, y, heading

    def health(self, m):
        t = stamp(m.stamp)
        if not t or m.frame_id != 'map':
            self.fixes = 0
        elif self.seed_ns and t > max(self.seed_ns, self.last_fix) and 0 <= self.now_ns()-t < 1250000000:
            self.last_fix = t
            self.fixes += 1

    def inputs(self):
        return (self.odom is not None and 0 <= self.now_ns()-self.odom[0] < 500000000
                and len(self.clouds) == 8 and 0 <= self.now_ns()*1e-9-self.clouds[-1][0] < .6
                and self.clouds[-1][0]-self.clouds[0][0] < 4.
                and all(self.count_publishers(k) == 1 for k in
                        ('/navigation/lio_cloud', '/navigation/lio_odom', LOCALIZATION_TOPIC)))

    def wait(self, condition, seconds, reason):
        end = time.monotonic()+seconds
        while not condition():
            if time.monotonic() >= end:
                raise RuntimeError(reason)
            rclpy.spin_once(self, timeout_sec=.04)

    def confirmed(self, expected, tolerance=SEARCH_TOLERANCE):
        nav = self.current('/navigation/state')
        if (not self.permitted() or not self.inputs() or self.fixes < 3
                or not 0 <= self.now_ns()-self.last_fix < 1250000000
                or nav.get('ready') is not True or nav.get('active') is not False
                or nav.get('fault') is not False or nav.get('allow_motion') is not False
                or not self.seed_ns < nav.get('stamp_ns', 0) <= self.now_ns()):
            return False
        try:
            tf = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except TransformException:
            return False
        x, y, heading = expected
        t = tf.transform.translation
        return (stamp(tf.header.stamp) >= self.last_fix and 0 <= self.now_ns()-stamp(tf.header.stamp) < 500000000
                and math.hypot(t.x-x, t.y-y) < tolerance[0]
                and abs(math.remainder(yaw(tf.transform.rotation)-heading, 2*math.pi)) < tolerance[1])

    def run(self):
        world = load_map(os.environ['NAV_MAP'], os.environ['NAV_CLOUD_MAP'])
        self.wait(lambda: self.permitted() and self.inputs() and self.seed.get_subscription_count() > 0,
                  25., 'localization_inputs_missing')
        operator = self.operator_hint()
        if operator is not None:
            x, y, heading = operator
            self.get_logger().info(f'using operator pose x={x:.3f} y={y:.3f} yaw={heading:.3f}; '
                                   'global search skipped')
        else:
            # Point-LIO right after a module restart, or a near-symmetric room, can leave the best
            # pose only marginally ahead. Retry on completely new scans while stationary and
            # disarmed; the runtime still stops the worker after 100 s or on any motion/authority.
            deadline = time.monotonic()+28.

            def fresh(attempt):
                if attempt:
                    newest = self.clouds[-1][0]
                    self.wait(lambda: self.permitted() and self.inputs() and self.clouds[0][0] > newest,
                              max(.1, min(8., deadline-time.monotonic())), 'localization_inputs_missing')
                if time.monotonic() >= deadline:
                    raise RuntimeError('global_search_timeout')
                _, center, heading = self.odom
                scan = np.vstack([p for _, p in self.clouds])
                scan[:, :2] -= center
                return center, heading, scan

            def solve(data):
                with ThreadPoolExecutor(max_workers=1) as pool:
                    result = pool.submit(match, world, data[2])
                    self.wait(result.done, max(1., deadline-time.monotonic()), 'global_search_timeout')
                    try:
                        return result.result()
                    except ValueError as exc:
                        self.get_logger().warning(f'global search rejected: {exc}')
                        raise

            (center, heading, _), (x, y, angle, score, runner) = first_clear_match(fresh, solve, 6)
            if (not self.permitted() or not self.inputs() or np.linalg.norm(self.odom[1]-center) > .06
                    or abs(math.remainder(self.odom[2]-heading, 2*math.pi)) > .05):
                raise RuntimeError('vehicle_or_authority_changed')
            x, y = np.array([x, y]) + (self.odom[1]-center) @ rotation(angle)
            heading = angle+self.odom[2]
            if not all(math.isfinite(v) for v in (x, y, heading)):
                raise RuntimeError('invalid_global_pose')
            self.get_logger().info(f'global candidate x={x:.3f} y={y:.3f} yaw={heading:.3f} '
                                   f'support={score:.3f} alternative={runner:.3f}')
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(heading/2), math.cos(heading/2)
        self.seed_ns = stamp(m.header.stamp)
        self.seed.publish(m)
        # Nav2 can take ~30 s to activate after the module restart on a loaded Jetson; small_gicp
        # registers meanwhile. Wait for it first so a correct pose is not rejected for timing alone.
        self.wait(lambda: self.current('/navigation/state').get('ready') is True, NAV_READY_TIMEOUT_S,
                  'navigation_not_ready')
        tolerance = OPERATOR_TOLERANCE if operator is not None else SEARCH_TOLERANCE
        self.wait(lambda: self.confirmed((x, y, heading), tolerance), 12., 'registration_not_confirmed')
        self.get_logger().info('Global pose confirmed by fresh registration, TF and navigation')


def main():
    rclpy.init()
    node = Search(int(sys.argv[1]))
    try:
        node.run()
    except Exception as exc:
        node.get_logger().error(f'Global localization failed: {exc}')
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
