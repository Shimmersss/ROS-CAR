"""Container side: Webots poses and scans in, wheel commands out. Localization is the simulated truth.

Navigation, guard and gateway are the unmodified programs from this repository."""
from collections import deque
import json
import math
import os
import socket
import threading
import time

from demo_interfaces.srv import SetRuntimeMode
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
COMMAND_TIMEOUT_S = .5  # as the chassis driver
# Arrival delays measured in the car's log of 2026-12-23. They also matter for correctness: a scan that arrives
# together with its transform can deadlock the message filter in Nav2's costmaps.
POSE_DELAY_S, SCAN_DELAY_S = .05, .115


def rotation(q, yaw):
    q.z, q.w = math.sin(yaw/2), math.cos(yaw/2)


class Bridge(Node):
    def __init__(self):
        super().__init__('field_bridge')
        self.command, self.command_at = (0., 0.), -math.inf
        self.nav, self.guard, self.runtime, self.conformal, self.goal, self.plan, self.note = {}, {}, {}, {}, None, [], ''
        self.queue, self.count = deque(), 0
        self.create_timer(.005, self.flush, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.tf, self.fixed = TransformBroadcaster(self), StaticTransformBroadcaster(self)
        self.fixed.sendTransform(self.transform('base_footprint', 'mid360_scan', (0., 0., 0.)))
        self.lio = self.create_publisher(Odometry, '/navigation/lio_odom', 10)
        self.wheels = self.create_publisher(Odometry, '/odom', 10)
        self.scans = self.create_publisher(LaserScan, '/scan', 10)
        self.health = self.create_publisher(Header, '/navigation/localization_health', 1)
        self.goals = self.create_publisher(PoseStamped, '/navigation/goal_pose', 1)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        for topic, key in (('/navigation/state', 'nav'), ('/control/state', 'guard'), ('/robot/state', 'runtime'), ('/navigation/conformal_debug', 'conformal')):
            self.create_subscription(String, topic, lambda m, k=key: setattr(self, k, json.loads(m.data)), 10)
        self.create_subscription(PoseStamped, '/navigation/active_goal', self.on_goal, 10)
        self.create_subscription(Path, '/plan', self.on_plan, 1)
        self.mode = self.create_client(SetRuntimeMode, '/robot/set_mode')
        self.stop = self.create_client(Trigger, '/robot/stop')
        self.reset = self.create_client(Trigger, '/control/reset_fault')

    def transform(self, parent, child, pose):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = parent, child
        t.header.stamp = self.get_clock().now().to_msg()
        t.transform.translation.x, t.transform.translation.y = pose[0], pose[1]
        rotation(t.transform.rotation, pose[2])
        return t

    def on_command(self, m):
        self.command, self.command_at = (m.linear.x, m.angular.z), time.monotonic()

    def on_goal(self, m):
        self.goal = [m.pose.position.x, m.pose.position.y]

    def on_plan(self, m):
        self.plan = [[round(p.pose.position.x, 2), round(p.pose.position.y, 2)] for p in m.poses[::4]]

    def ask(self, item):
        if item['do'] == 'goal':
            goal = PoseStamped()
            goal.header.frame_id, goal.header.stamp = 'map', self.get_clock().now().to_msg()
            goal.pose.position.x, goal.pose.position.y = float(item['x']), float(item['y'])
            rotation(goal.pose.orientation, item['yaw'])
            self.goals.publish(goal)
            print(f'goal ({item["x"]:.2f}, {item["y"]:.2f}) sent to {self.goals.get_subscription_count()} subscribers, '
                  f'navigation says {self.nav.get("reason")}', flush=True)
            self.note = ''
            return
        client, request = {'arm': (self.mode, SetRuntimeMode.Request(mode='NAVIGATION')),
                           'stop': (self.stop, Trigger.Request()), 'reset': (self.reset, Trigger.Request())}[item['do']]
        if not client.service_is_ready():
            self.note = 'navigation_not_ready'
            return

        def done(future):
            answer = future.result()
            self.note = '' if answer.success else getattr(answer, 'detail', '') or getattr(answer, 'message', '')
        client.call_async(request).add_done_callback(done)

    def later(self, delay, publish):
        self.queue.append((time.monotonic()+delay, publish))

    def flush(self):
        now = time.monotonic()
        for item in [q for q in list(self.queue) if q[0] <= now]:
            self.queue.remove(item)
            item[1]()

    def feed(self, data):
        pose = data['pose']
        t = self.transform('odom', 'base_footprint', pose)
        o = Odometry(header=t.header, child_frame_id='base_footprint')
        o.pose.pose.position.x, o.pose.pose.position.y = pose[0], pose[1]
        o.pose.pose.orientation = t.transform.rotation
        o.twist.twist.linear.x, o.twist.twist.angular.z = data['v'], data['w']
        self.count += 1
        if self.count % 2:  # wheel feedback comes straight from the chassis
            self.wheels.publish(o)
        if data.get('scan'):  # pose and scan come from the same lidar frame, about 10 Hz
            s = LaserScan()
            s.header.frame_id, s.header.stamp = 'mid360_scan', t.header.stamp
            s.angle_min, s.angle_increment = -math.pi, math.pi/180
            s.angle_max = s.angle_min+359*s.angle_increment
            s.range_min, s.range_max = .1, 10.
            s.ranges = [math.inf if r is None else float(r) for r in data['scan']]
            fixed = self.transform('map', 'odom', (0., 0., 0.))  # from registration on the car, never static
            fixed.header.stamp = t.header.stamp

            def poses():
                self.tf.sendTransform([fixed, t])
                self.lio.publish(o)
                self.health.publish(Header(stamp=t.header.stamp, frame_id='map'))
            self.later(POSE_DELAY_S, poses)
            self.later(SCAN_DELAY_S, lambda: self.scans.publish(s))
        for item in data['asks']:
            self.ask(item)

    def answer(self):
        active = bool(self.nav.get('active'))
        fresh = time.monotonic()-self.command_at < COMMAND_TIMEOUT_S
        return dict(cmd=self.command if fresh else (0., 0.), goal=self.goal if active else None,
                    plan=self.plan if active else [], reason=self.nav.get('reason', 'starting'),
                    fault=self.nav.get('fault', ''), escape=self.nav.get('escape'), note=self.note,
                    guard=[self.guard.get('authority_state'), self.guard.get('reason'), self.guard.get('holding', '')],
                    mode=[self.runtime.get('mode'), self.runtime.get('phase'), self.runtime.get('detail', '')],
                    conformal=self.conformal)


def main():
    rclpy.init()
    node = Bridge()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    server = socket.create_server(('0.0.0.0', int(os.environ.get('FIELD_BRIDGE_PORT', 18773))))
    print('Bridge waiting for Webots', flush=True)
    while True:
        peer, _ = server.accept()
        peer.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        with peer:
            for line in peer.makefile('rb'):
                try:
                    node.feed(json.loads(line))
                    peer.sendall(json.dumps(node.answer()).encode()+b'\n')
                except OSError:
                    break


if __name__ == '__main__':
    main()
