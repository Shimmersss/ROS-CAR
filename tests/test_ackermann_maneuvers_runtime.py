"""Actual Humble Smac/RPP/guard test with synthetic MID360 odometry and scan."""
from argparse import ArgumentParser
import json
import math
from pathlib import Path
import signal
import subprocess
from tempfile import TemporaryDirectory
import time

from geometry_msgs.msg import PoseStamped, TransformStamped, Twist, TwistStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import SmoothPath
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from roscar_interfaces.srv import AuthorizeMotion, SetControlMode
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


class Fixture(Node):
    def __init__(self):
        super().__init__('ackermann_maneuvers_fixture')
        self.rear_obstacle = None
        self.send_wheel_feedback = True
        self.final, self.raw, self.requests = [], [], []
        self.retries = set()
        self.nav, self.control = {}, {}
        self.global_grids = 0
        self.goal_pub = self.create_publisher(PoseStamped, '/navigation/goal_pose', 10)
        self.odom_pub = self.create_publisher(Odometry, '/navigation/lio_odom', 10)
        self.wheel_pub = self.create_publisher(Odometry, '/odom', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', qos)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.on_global_grid, qos)
        self.create_subscription(Twist, '/cmd_vel', self.final.append, 10)
        self.create_subscription(Twist, '/navigation/cmd_vel_raw', self.raw.append, 10)
        self.create_subscription(TwistStamped, '/chassis/cmd_vel', self.requests.append, 10)
        self.create_subscription(String, '/navigation/state', self.on_nav, 10)
        self.create_subscription(String, '/control/state', self.on_control, 10)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.static_tf.sendTransform([self.transform('map', 'odom'),
                                     self.transform('base_footprint', 'mid360_scan')])
        floor = OccupancyGrid()
        floor.header.frame_id = 'map'
        floor.header.stamp = self.get_clock().now().to_msg()
        floor.info.width = floor.info.height = 160
        floor.info.resolution = .05
        floor.info.origin.position.x = floor.info.origin.position.y = -4.
        floor.info.origin.orientation.w = 1.
        floor.data = [100 if row in (0, 159) or col in (0, 159) else 0
                      for row in range(160) for col in range(160)]
        self.map_pub.publish(floor)
        self.create_timer(.025, self.feed)

    def transform(self, parent, child):
        transform = TransformStamped()
        transform.header.frame_id = parent
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.child_frame_id = child
        transform.transform.rotation.w = 1.
        return transform

    def on_nav(self, msg):
        self.nav = json.loads(msg.data)
        reason = self.nav.get('reason', '')
        if reason.startswith('goal_retry:'):
            self.retries.add(reason)

    def on_control(self, msg):
        self.control = json.loads(msg.data)

    def on_global_grid(self, msg):
        if msg.info.width > 0:
            self.global_grids += 1

    def feed(self):
        transform = self.transform('odom', 'base_footprint')
        self.tf.sendTransform(transform)
        odom = Odometry(header=transform.header, child_frame_id=transform.child_frame_id)
        odom.pose.pose.orientation.w = 1.
        self.odom_pub.publish(odom)
        if self.send_wheel_feedback:
            self.wheel_pub.publish(odom)
        scan = LaserScan()
        scan.header.frame_id = 'mid360_scan'
        scan.header.stamp = transform.header.stamp
        scan.angle_min, scan.angle_max = -math.pi, math.pi
        scan.angle_increment = math.pi/180
        scan.range_min, scan.range_max = .10, 8.
        ranges = [3.] * 361
        if self.rear_obstacle is not None:
            ranges[0] = ranges[-1] = self.rear_obstacle
        scan.ranges = ranges
        self.scan_pub.publish(scan)

    def send_goal(self, x=-1.5):
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = x
        goal.pose.orientation.w = 1.
        self.goal_pub.publish(goal)


def wait(node, proc, predicate, timeout=15.):
    end = time.monotonic()+timeout
    while time.monotonic() < end and proc.poll() is None:
        rclpy.spin_once(node, timeout_sec=.03)
        if predicate():
            return
    raise AssertionError(f'Timed out: navigation={node.nav}, guard={node.control}, launch={proc.poll()}')


def verify_smoother(node, proc):
    client = ActionClient(node, SmoothPath, 'smooth_path')
    wait(node, proc, lambda: client.server_is_ready() and node.global_grids >= 2)
    path = NavPath()
    path.header.frame_id = 'map'
    path.header.stamp = node.get_clock().now().to_msg()
    for i in range(33):
        angle = math.pi*i/32
        y = (.14 + .015*math.sin(10.*angle))*math.sin(angle)
        slope = ((.14 + .015*math.sin(10.*angle))*math.cos(angle)
                 + .15*math.cos(10.*angle)*math.sin(angle))*math.pi/1.6
        yaw = math.atan(slope)
        pose = PoseStamped(header=path.header)
        pose.pose.position.x, pose.pose.position.y = i*.05, y
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2.), math.cos(yaw/2.)
        path.poses.append(pose)
    request = SmoothPath.Goal(path=path, smoother_id='ackermann_jerk', check_for_collisions=True,
                              max_smoothing_duration=Duration(seconds=.35).to_msg())
    future = client.send_goal_async(request)
    wait(node, proc, future.done)
    handle = future.result()
    assert handle.accepted
    future = handle.get_result_async()
    wait(node, proc, future.done)
    result = future.result().result
    assert result.was_completed and len(result.path.poses) > len(path.poses)
    assert result.path.poses[0].pose.position == path.poses[0].pose.position
    assert result.path.poses[-1].pose.position == path.poses[-1].pose.position
    print(f'PASS live smoother action used costmap; {len(path.poses)} → {len(result.path.poses)} path poses', flush=True)


def run_trial(node, proc, directional, rear_distance):
    lifecycle = node.create_client(GetState, '/bt_navigator/get_state')
    wait(node, proc, lambda: lifecycle.service_is_ready(), timeout=40.)
    active = False
    end = time.monotonic()+30.
    while not active and time.monotonic() < end:
        future = lifecycle.call_async(GetState.Request())
        wait(node, proc, future.done)
        active = future.result().current_state.label == 'active'
    assert active
    wait(node, proc, lambda: node.nav.get('ready') and node.control.get('authority_state') == 'DISARMED')
    if not directional:
        verify_smoother(node, proc)
    node.send_goal()
    wait(node, proc, lambda: node.nav.get('reason') == 'goal_rejected:authorize_motion_guard_external_first')
    assert node.final and all(msg.linear.x == 0. and msg.angular.z == 0. for msg in node.final)

    if directional:
        node.send_wheel_feedback = False
        node.rear_obstacle = rear_distance

    mode = node.create_client(SetControlMode, '/control/set_mode')
    authorize = node.create_client(AuthorizeMotion, '/control/authorize')
    wait(node, proc, lambda: mode.service_is_ready() and authorize.service_is_ready())
    future = mode.call_async(SetControlMode.Request(mode='EXTERNAL'))
    wait(node, proc, future.done)
    response = future.result()
    assert response.success, response.message
    if directional:
        wait(node, proc, lambda: node.control.get('reason') == 'wheel_feedback_stale')
        assert all(msg.linear.x == 0. and msg.angular.z == 0. for msg in node.final)
        node.send_wheel_feedback = True
    wait(node, proc, lambda: node.control.get('authority_epoch') == response.authority_epoch
         and node.control.get('reason') == 'clear')
    future = authorize.call_async(AuthorizeMotion.Request(mode='EXTERNAL', authority_epoch=response.authority_epoch))
    wait(node, proc, future.done)
    assert future.result().success, future.result().message
    wait(node, proc, lambda: node.nav.get('armed_epoch') == response.authority_epoch)

    if directional:
        node.send_goal(x=1.5)
        wait(node, proc, lambda: any(msg.linear.x > .09 for msg in node.final), timeout=30.)
        assert node.control.get('authority_state') == 'ARMED_MANUAL'
        print(f'PASS directional guard authorized forward escape with a rear return at {rear_distance:.2f} m', flush=True)
        node.send_wheel_feedback = False
        wait(node, proc, lambda: node.control.get('last_fault') == 'wheel_feedback_stale'
             and node.control.get('authority_state') == 'FAULT' and not node.nav.get('active', True))
        node.final.clear()
        wait(node, proc, lambda: len(node.final) >= 10)
        assert all(msg.linear.x == 0. and msg.angular.z == 0. for msg in node.final)
        print('PASS loss of wheel feedback stopped the active Nav2 goal', flush=True)
        return

    node.send_goal(x=10.)  # Outside the costmap: planning aborts without any executable path.
    wait(node, proc, lambda: node.nav.get('reason') == 'goal_failed:6', timeout=20.)
    assert node.retries == {'goal_retry:1', 'goal_retry:2'} and node.control.get('authority_state') == 'ARMED_MANUAL'
    assert all(msg.linear.x == 0. and msg.angular.z == 0. for msg in node.final)
    print('PASS infeasible goal retried twice at zero speed under the same authorization', flush=True)

    node.send_goal()
    wait(node, proc, lambda: any(msg.linear.x < -.09 for msg in node.final), timeout=30.)
    raw = min(msg.linear.x for msg in node.raw)
    final = min(msg.linear.x for msg in node.final)
    assert raw < -.1 and -.100001 <= final < -.09, (raw, final)
    assert all(abs(msg.angular.z) <= abs(msg.linear.x)/.4+1.e-6 for msg in node.final)
    assert all(msg.twist.linear.x >= -.100001 for msg in node.requests)
    print(f'PASS actual Reeds–Shepp/RPP reverse; raw {raw:.3f} m/s, final {final:.3f} m/s', flush=True)

    node.rear_obstacle = .40
    wait(node, proc, lambda: node.control.get('last_fault') == 'obstacle_in_stopping_envelope'
         and node.control.get('authority_state') == 'FAULT')
    wait(node, proc, lambda: not node.nav.get('active', True))
    node.rear_obstacle = None
    node.final.clear()
    wait(node, proc, lambda: len(node.final) >= 10)
    assert all(msg.linear.x == 0. and msg.angular.z == 0. for msg in node.final)
    assert node.control.get('authority_state') == 'FAULT'
    print('PASS disarmed goal rejected; rear obstacle latched guard, canceled navigation, and held zero', flush=True)


def main(directional, calibrated_geometry):
    with TemporaryDirectory() as temp, open('/tmp/ackermann-maneuvers-test.log', 'w') as log:
        fixture_launch = Path(temp)/'fixture.launch.py'
        # Replace only the hardware input processes. Use the installed production launch
        # with actual Nav2, velocity adapter, goal navigator and motion_guard processes.
        fixture_launch.write_text('''from pathlib import Path
import runpy
from ament_index_python.packages import get_package_share_directory

share = Path(get_package_share_directory('navigation_bringup'))
nav = runpy.run_path(str(share/'launch/navigation.launch.py'))
nav['mid360_launch'].point_lio_node = lambda *_: None
nav['mid360_launch'].processing_nodes = lambda _cfg, **_options: []

def generate_launch_description():
    start = nav['start']
    nav['generate_launch_description'].__globals__['start'] = lambda context: [
        action for action in start(context) if action is not None]
    return nav['generate_launch_description']()
''')
        from ament_index_python.packages import get_package_share_directory
        config = Path(get_package_share_directory('navigation_bringup'))/'config'
        safety_path = config/'safety_estimate.yaml'
        if calibrated_geometry:
            import yaml
            safety = yaml.safe_load(safety_path.read_text())
            safety['/**']['ros__parameters'].update(directional_min_turn_radius_m=.35,
                                                    directional_rear_axle_x_m=-.07)
            safety_path = Path(temp)/'synthetic_safety.yaml'
            safety_path.write_text(yaml.safe_dump(safety))
        proc = subprocess.Popen(['ros2', 'launch', str(fixture_launch), 'task:=goal', 'mode:=external',
                                 'ackermann_maneuvers:=true', 'start_lidar_driver:=false',
                                 'directional_clearance:='+str(directional).lower(),
                                 'motion_enabled:=true', 'emergency_kws_required:=false',
                                 'rectangular_footprint:='+str(directional).lower(),
                                 'mid360_config:='+str(config/'mid360_estimate.yaml'),
                                 'safety_config:='+str(safety_path)],
                                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        rclpy.init()
        node = Fixture()
        try:
            run_trial(node, proc, directional, .40 if calibrated_geometry else .50)
        finally:
            node.destroy_node()
            rclpy.shutdown()
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=22.)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
                    raise


if __name__ == '__main__':
    parser = ArgumentParser()
    parser.add_argument('--directional', action='store_true')
    parser.add_argument('--calibrated-geometry', action='store_true')
    args = parser.parse_args()
    main(args.directional or args.calibrated_geometry, args.calibrated_geometry)
