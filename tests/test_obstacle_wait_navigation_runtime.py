"""Real Nav2, adapter, goal navigator and guard in a synthetic corridor with a simulated car.

A wall of people closes the corridor, then leaves: the car must stop without a fault and finish
the one goal it was given. A 0.9 m doorway on the way checks that the close-quarters profile
lets the car through. Nothing here is a measurement of the real car."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from roscar_interfaces.srv import AuthorizeMotion, SetControlMode
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
WALL, END, DOOR_X, DOOR_HALF = 1.2, 14., 2.0, .45
DOOR = [((DOOR_X, side*DOOR_HALF), (DOOR_X, side*WALL)) for side in (-1, 1)]
PEOPLE = [((5., -WALL), (5., WALL))]
WALLS = [((-2., WALL), (END, WALL)), ((-2., -WALL), (END, -WALL)), ((-2., -WALL), (-2., WALL)),
         ((END, -WALL), (END, WALL))]


def cast(x, y, angle, segments):
    dx, dy = math.cos(angle), math.sin(angle)
    best = math.inf
    for (ax, ay), (bx, by) in segments:
        ex, ey = bx-ax, by-ay
        den = dx*ey-dy*ex
        if abs(den) < 1e-9:
            continue
        t = ((ax-x)*ey-(ay-y)*ex)/den
        u = ((ax-x)*dy-(ay-y)*dx)/den
        if t > 0 and 0 <= u <= 1:
            best = min(best, t)
    return best


class Car(Node):
    def __init__(self, wall=False):
        super().__init__('obstacle_wait_fixture')
        self.x = self.y = self.yaw = self.v = self.w = 0.
        if wall:  # nose slanted at the left wall
            self.y, self.yaw = .92, .45
        self.command_at = self.last = time.monotonic()
        self.command = (0., 0.)
        self.segments = WALLS+DOOR+PEOPLE
        self.nav, self.control, self.reasons, self.states = {}, {}, set(), set()
        self.goal_pub = self.create_publisher(PoseStamped, '/navigation/goal_pose', 10)
        self.odom_pub = self.create_publisher(Odometry, '/navigation/lio_odom', 10)
        self.wheel_pub = self.create_publisher(Odometry, '/odom', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', qos)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.create_subscription(String, '/navigation/state', self.on_nav, 10)
        self.create_subscription(String, '/control/state', self.on_control, 10)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.static_tf.sendTransform([self.transform('map', 'odom'), self.transform('base_footprint', 'mid360_scan')])
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info.width, grid.info.height, grid.info.resolution = 340, 60, .05
        grid.info.origin.position.x, grid.info.origin.position.y = -2.5, -1.5
        grid.info.origin.orientation.w = 1.
        def cell(col, row):
            x, y = -2.5+(col+.5)*.05, -1.5+(row+.5)*.05
            # The recorded map wall was a cell closer than the scan showed.
            return 0 if -2. < x < END and abs(y) < WALL-(.05 if wall else 0.) else 100
        grid.data = [cell(c, r) for r in range(60) for c in range(340)]
        self.map_pub.publish(grid)
        self.lost = set()  # inputs that stopped arriving
        self.create_timer(.025, self.feed)
        self.create_timer(.1, self.scan)

    def transform(self, parent, child):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = parent, child
        t.header.stamp = self.get_clock().now().to_msg()
        t.transform.rotation.w = 1.
        return t

    def on_command(self, m):
        self.command, self.command_at = (m.linear.x, m.angular.z), time.monotonic()

    def on_nav(self, m):
        self.nav = json.loads(m.data)
        self.reasons.add(self.nav['reason'])

    def on_control(self, m):
        self.control = json.loads(m.data)
        if self.control['command_mode'] == 'EXTERNAL':
            self.states.add((self.control['authority_state'], self.control['reason']))

    def feed(self):
        now = time.monotonic()
        dt, self.last = now-self.last, now
        goal = self.command if now-self.command_at < .5 else (0., 0.)
        # First-order car: 0.5 m/s2 changes in speed, yaw rate follows the same curvature.
        self.v += max(-.5*dt, min(.5*dt, goal[0]-self.v))
        self.w = goal[1]*self.v/goal[0] if goal[0] else 0.
        self.x += self.v*math.cos(self.yaw)*dt
        self.y += self.v*math.sin(self.yaw)*dt
        self.yaw += self.w*dt
        t = self.transform('odom', 'base_footprint')
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(self.yaw/2), math.cos(self.yaw/2)
        if 'pose' not in self.lost:
            self.tf.sendTransform(t)
        o = Odometry(header=t.header, child_frame_id='base_footprint')
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation = t.transform.rotation
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.v, self.w
        if 'pose' not in self.lost:
            self.odom_pub.publish(o)
        if 'wheels' not in self.lost:
            self.wheel_pub.publish(o)
        for (ax, ay), (bx, by) in self.segments:  # URDF body never touches anything
            # All segments are axis aligned. Clip against the oriented body on
            # the segment and body axes (separating axis theorem).
            c, sn = math.cos(self.yaw), math.sin(self.yaw)
            dx, dy = (ax+bx)/2-self.x-.033*c, (ay+by)/2-self.y-.033*sn
            def separated(u, v):
                extent = abs((bx-ax)*u+(by-ay)*v)/2 + .136*abs(c*u+sn*v) + .095*abs(c*v-sn*u)
                return abs(dx*u+dy*v) > extent
            assert any(separated(*axis) for axis in ((1., 0.), (0., 1.), (c, sn), (-sn, c))), 'collision'

    def scan(self):
        s = LaserScan()
        s.header.frame_id, s.header.stamp = 'mid360_scan', self.get_clock().now().to_msg()
        s.angle_min, s.angle_increment = -math.pi, math.pi/180
        s.angle_max = s.angle_min+359*s.angle_increment
        s.range_min, s.range_max = .1, 10.
        ranges = [cast(self.x, self.y, self.yaw+s.angle_min+i*s.angle_increment, self.segments) for i in range(360)]
        s.ranges = [r if r <= 10. else math.inf for r in ranges]
        if 'scan' not in self.lost:
            self.scan_pub.publish(s)


def main():
    gaps = "--data-gaps" in sys.argv
    wall = "--wall" in sys.argv
    detour = "--detour" in sys.argv or gaps or wall
    share = Path(get_package_share_directory('navigation_bringup'))
    with TemporaryDirectory() as temp, open('/tmp/obstacle-wait-test-wall.log' if wall else '/tmp/obstacle-wait-test-gaps.log' if gaps else '/tmp/obstacle-wait-test-detour.log' if detour else '/tmp/obstacle-wait-test.log', 'w') as log:
        launch = Path(temp)/'fixture.launch.py'
        launch.write_text('''from pathlib import Path
import runpy
from ament_index_python.packages import get_package_share_directory
nav = runpy.run_path(str(Path(get_package_share_directory('navigation_bringup'))/'launch/navigation.launch.py'))
nav['mid360_launch'].point_lio_node = lambda *_: None
nav['mid360_launch'].processing_nodes = lambda _cfg, **_options: []
names = nav['generate_launch_description'].__globals__
if PATH_CLEARANCE:  # as on the car: the guard checks the arc being driven
    guard = names['guard_parameters']
    names['guard_parameters'] = lambda *a, **k: guard(*a, **k)+[{
        'path_clearance': True, 'directional_rear_axle_x_m': -.07}]
def generate_launch_description():
    start = nav['start']
    nav['generate_launch_description'].__globals__['start'] = lambda context: [
        a for a in start(context) if a is not None]
    return nav['generate_launch_description']()
'''.replace('PATH_CLEARANCE', str(wall)))
        env = dict(os.environ, XDG_STATE_HOME=temp)
        proc = subprocess.Popen(['ros2', 'launch', str(launch), 'task:=goal', 'mode:=external',
                                 'start_lidar_driver:=false', 'directional_clearance:=true', 'motion_enabled:=true',
                                 'emergency_kws_required:=false', 'rectangular_footprint:=true',
                                 'nav_speed_mps:=0.10', 'resume_on_clear:=true', 'blocked_wait_s:=120.0',
                                 'check_progress:=true', f'ackermann_maneuvers:={str(wall).lower()}',
                                 f'mid360_config:={share}/config/mid360_estimate.yaml',
                                 f'safety_config:={share}/config/safety_urdf.yaml'],
                                stdout=log, stderr=subprocess.STDOUT, start_new_session=True, env=env)
        rclpy.init()
        node = Car(wall)
        if detour:
            node.segments = WALLS

        def wait(predicate, timeout, what):
            end = time.monotonic()+timeout
            while time.monotonic() < end and proc.poll() is None:
                rclpy.spin_once(node, timeout_sec=.02)
                if predicate():
                    return
            raise AssertionError(f'{what}: x={node.x:.2f} y={node.y:.2f} nav={node.nav} guard={node.control}')

        def armed():
            assert node.control['authority_state'] == 'ARMED_MANUAL', node.control

        def run(seconds):
            end = time.monotonic()+seconds
            wait(lambda: time.monotonic() > end, seconds+5, 'spin')

        try:
            lifecycle = node.create_client(GetState, '/bt_navigator/get_state')
            wait(lifecycle.service_is_ready, 60, 'nav2')
            end = time.monotonic()+60.
            label = ''
            while label != 'active':
                assert time.monotonic() < end, label
                future = lifecycle.call_async(GetState.Request())
                wait(future.done, 15, 'lifecycle')
                label = future.result().current_state.label
            mode = node.create_client(SetControlMode, '/control/set_mode')
            arm = node.create_client(AuthorizeMotion, '/control/authorize')
            wait(lambda: mode.service_is_ready() and arm.service_is_ready(), 15, 'guard')
            future = mode.call_async(SetControlMode.Request(mode='EXTERNAL'))
            wait(future.done, 5, 'mode')
            epoch = future.result().authority_epoch
            wait(lambda: node.control.get('authority_epoch') == epoch and node.control.get('reason') == 'clear', 15, 'clear')
            future = arm.call_async(AuthorizeMotion.Request(mode='EXTERNAL', authority_epoch=epoch))
            wait(future.done, 5, 'arm')
            assert future.result().success, future.result().message
            wait(lambda: node.nav.get('armed_epoch') == epoch, 5, 'epoch')
            run(3.)
            goal = PoseStamped()
            goal.header.frame_id, goal.header.stamp = 'map', node.get_clock().now().to_msg()
            goal.pose.position.x, goal.pose.orientation.w = (5. if detour else 7.), 1.
            # The people are visible from the start, so drive first with an open corridor.
            node.segments = WALLS if detour else WALLS+DOOR
            run(2.)
            node.goal_pub.publish(goal)
            if wall:
                wait(lambda: node.nav['reason'] == 'backing_off', 30, 'start backing off')
                wait(lambda: node.nav['reason'] != 'backing_off', 15, 'finish backing off')
                moved = math.hypot(node.x, node.y-.92)
                assert .04 < moved < .3 and node.y < .92, (node.x, node.y)
                print(f'PASS backed {moved:.2f} m off the wall without a new goal', flush=True)
                wait(lambda: node.nav['reason'] == 'goal_reached', 75, 'reach the goal')
                armed()
                assert abs(node.x-5.) < .4 and node.control['authority_epoch'] == epoch
                print(f'PASS goal reached at x={node.x:.2f} with one goal and one authorization', flush=True)
                return
            if gaps:
                for lost in ('scan', 'pose', 'wheels'):
                    start = node.x
                    wait(lambda: node.x > start+.3 and node.v > .05, 30, 'drive before losing '+lost)
                    node.lost.add(lost)
                    wait(lambda: node.v == 0. and node.command == (0., 0.), 3., 'stop without '+lost)
                    held = node.x
                    run(3.)
                    armed()
                    assert node.x == held and node.nav['active'] and not node.nav['fault'], node.nav
                    assert node.control['holding'] or node.nav['reason'] == 'waiting_for_inputs', (node.control, node.nav)
                    node.lost.clear()
                    back = time.monotonic()
                    wait(lambda: node.x > held+.05, 15, 'continue after '+lost)
                    print(f'PASS {lost} lost: stopped, then drove on {time.monotonic()-back:.1f} s after it returned', flush=True)
                wait(lambda: node.nav['reason'] == 'goal_reached', 60, 'reach the goal')
                armed()
                assert abs(node.x-5.) < .4 and node.control['authority_epoch'] == epoch
                print(f'PASS goal reached at x={node.x:.2f} with one goal and one authorization', flush=True)
                return
            if detour:
                wait(lambda: node.x > .3, 20, 'start straight')
                assert abs(node.y) < .1
                node.segments = WALLS+[((2.6, -.55), (2.6, .1))]
                wait(lambda: node.x >= 2.6, 60, 'pass persistent obstacle')
                assert node.y > .195 or node.y < -.645, node.y
                print(f'PASS detoured at y={node.y:+.2f}', flush=True)
                wait(lambda: node.nav['reason'] == 'goal_reached', 50, 'finish detour')
                armed()
                assert abs(node.x-5.) < .4 and node.control['authority_epoch'] == epoch
                print(f'PASS same goal reached at x={node.x:.2f}', flush=True)
                return
            wait(lambda: node.x > 2.6, 70, 'through the 0.9 m doorway')
            armed()
            print(f'PASS drove through a {2*DOOR_HALF:.1f} m doorway, y={node.y:+.2f}', flush=True)
            node.segments = WALLS+DOOR+PEOPLE
            wait(lambda: node.v == 0. and (node.nav['reason'] == 'waiting_for_clear_path' or node.control['obstacle_waiting']),
                 60, 'stop for people')
            stopped = node.x
            run(15.)
            armed()
            assert abs(node.x-stopped) < .6 and node.x+.169 < 5., (stopped, node.x)
            print(f'PASS waited {5.-node.x-.169:.2f} m from people without a fault', flush=True)
            # Close in on a moving car as well: inside the stopping envelope.
            node.segments = WALLS+DOOR
            left = time.monotonic()
            held = node.x
            wait(lambda: node.command[0] > 0., 30, 'forward after clear path')
            resumed = time.monotonic()-left
            wait(lambda: node.x > held+.3, 30, 'resume without a new goal')
            armed()
            print(f'PASS resumed {resumed:.1f} s after they left, same goal and authorization', flush=True)
            person = node.x+.38  # inside the guard's stopping envelope
            node.segments = WALLS+DOOR+[((person, -.2), (person, .2))]
            wait(lambda: node.control['obstacle_waiting'], 5, 'guard pause')
            wait(lambda: node.v == 0., 5, 'step-in stop')
            gap = person-node.x-.169
            assert gap > .02, gap
            run(5.)
            armed()
            node.segments = WALLS+DOOR
            left = time.monotonic()
            wait(lambda: node.command[0] > 0., 25, 'step-in recovery')
            print(f'PASS step-in recovery after {time.monotonic()-left:.2f} s', flush=True)
            wait(lambda: node.nav['reason'] == 'goal_reached', 60, 'reach the goal')
            armed()
            assert abs(node.x-7.) < .4 and node.control['authority_epoch'] == epoch
            print(f'PASS step-in stopped {gap:.2f} m away; goal reached at x={node.x:.2f} with one goal', flush=True)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=22.)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)


if __name__ == '__main__':
    sys.exit(main())
