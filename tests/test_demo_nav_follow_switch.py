"""Isolated Humble regression with real guard processes and synthetic module inputs."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
from unittest.mock import patch

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist, TwistStamped
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import PointCloud2
from tf2_ros import StaticTransformBroadcaster
import rclpy
import yaml

from demo_interfaces.srv import SetRuntimeMode
from demo_motion.runtime_node import NAV_REQUEST, OPERATOR_POSE_TOPIC, RuntimeManager
from gamepad_teleop.node import GamepadTeleop
from navigation_bringup import last_pose
from navigation_bringup.guard_profile import guard_parameters
from person_interfaces.msg import FallAlarm, OwnerState, TargetState
from person_interfaces.srv import ClaimOwner
from roscar_api.announcements import PhaseAnnouncements
from roscar_interfaces.srv import AuthorizeMotion, SayText

ROOT = Path(__file__).resolve().parents[1]
DOMAIN = '231'
LB, RB, START, X, Y, B, BACK = 4, 5, 7, 2, 3, 1, 6


def params(**values):
    return [Parameter(name, value=value) for name, value in values.items()]


class GuardProcess:
    """Process-group fixture for containers without a user systemd manager."""
    def __init__(self, _root, state, probe):
        self.state, self.probe = state, probe
        self.process = None
        self.starts = []
        self.delay_lidar_start = False
        self.in_gap, self.release_start = threading.Event(), threading.Event()

    def active(self):
        return self.process is not None and self.process.poll() is None

    def start(self, profile):
        assert not self.active()
        assert self.probe.count_publishers('/cmd_vel') == 0
        assert self.probe.count_publishers('/control/state') == 0
        if profile == 'lidar' and self.delay_lidar_start:
            self.in_gap.set()
            assert self.release_start.wait(timeout=5.)
        if profile == 'camera':
            safety = Path(get_package_share_directory('motion_guard'))/'config/safety.yaml'
            overrides = dict(geometry_confirmed=True, stopping_model_confirmed=True, mount_calibrated=True,
                             emergency_kws_required=False, motion_enabled=True, expected_source='yolo',
                             target_frame='camera_color_optical_frame', command_mode='FOLLOW',
                             pause_on_fall=True, fall_resume_s=3., target_grace_s=.6, target_auto_recover=True,
                             external_max_linear_mps=.5, external_max_reverse_mps=.3)
        else:
            nav = Path(get_package_share_directory('navigation_bringup'))/'config'
            follow = yaml.safe_load((nav/'follow.yaml').read_text())['navigation_follow_goal']['ros__parameters']
            safety, overrides = guard_parameters(str(nav/'safety_estimate.yaml'), follow,
                                                lidar='mid360', task='goal', scan='auto',
                                                motion_enabled=True, emergency_kws_required=False)
        command = [sys.executable, __file__, '--guard-process', '--ros-args', '--params-file', str(safety)]
        for name, value in overrides.items():
            command.extend(('-p', f'{name}:={str(value).lower() if isinstance(value, bool) else value}'))
        self.process = subprocess.Popen(command, env=dict(os.environ, XDG_STATE_HOME=str(self.state)),
                                        start_new_session=True)
        self.starts.append((profile, self.process.pid))

    def stop(self):
        self.terminate(signal.SIGINT)

    def terminate(self, sig):
        if self.active():
            os.killpg(self.process.pid, sig)
            try:
                self.process.wait(timeout=6)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait(timeout=3)
                raise


class Modules:
    """Own only synthetic resources for the selected module."""
    def __init__(self, probe):
        self.node = probe
        self.lock = threading.Lock()
        self.current = None
        self.starts = []
        self.publishers, self.services = {}, []
        self.claims = self.cancels = 0
        self.nav_velocity = 0.
        self.nav_commands = []
        self.lio_fault = ''
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = probe.create_timer(.04, self.publish, clock=steady)
        self.static = StaticTransformBroadcaster(probe)
        transform = TransformStamped()
        transform.header.frame_id = 'base_link'
        transform.child_frame_id = 'mid360_scan'
        transform.transform.rotation.w = 1.
        self.static.sendTransform(transform)

    def active(self):
        return self.current is not None

    def start(self, profile):
        with self.lock:
            assert self.current is None
            if profile == 'PERCEPTION':
                for name, typ, topic in (
                    ('target', TargetState, '/perception/target_state'),
                    ('owner', OwnerState, '/perception/owner_state'),
                    ('fall', FallAlarm, '/perception/fall_alarm'),
                    ('follow', TwistStamped, '/demo/follow_request'),
                ):
                    self.publishers[name] = self.node.create_publisher(typ, topic, 10)
                self.services.append(self.node.create_service(ClaimOwner, '/perception/claim_owner', self.claim))
            elif profile in ('NAVIGATION', 'MAPPING'):
                if profile == 'MAPPING':
                    self.publishers['grid'] = self.node.create_publisher(OccupancyGrid, '/map', 1)
                    self.publishers['cloud'] = self.node.create_publisher(PointCloud2, '/navigation/lio_cloud', 1)
                    self.services.append(self.node.create_service(Trigger, '/navigation/save_map', self.cancel))
                self.publishers['scan'] = self.node.create_publisher(LaserScan, '/scan', 10)
                self.publishers['lio'] = self.node.create_publisher(String, '/navigation/lio_state', 10)
                self.lio_fault = ''  # a new Point-LIO process
                self.publishers['navigation'] = self.node.create_publisher(TwistStamped, NAV_REQUEST, 10)
                self.services.append(self.node.create_service(Trigger, '/navigation/cancel_goal', self.cancel))
            else:
                raise AssertionError(profile)
            self.starts.append(profile)
            self.current = profile

    def stop(self):
        with self.lock:
            for publisher in self.publishers.values():
                self.node.destroy_publisher(publisher)
            for service in self.services:
                self.node.destroy_service(service)
            self.publishers.clear()
            self.services.clear()
            if self.current == 'PERCEPTION':
                self.claims = 0
            self.current = None
            self.nav_velocity = 0.

    def claim(self, _request, response):
        self.claims += 1
        response.success = self.claims == 1
        response.message = 'claimed' if response.success else 'owner reserved'
        return response

    def cancel(self, _request, response):
        self.cancels += 1
        self.nav_velocity = 0.
        response.success = True
        return response

    def publish(self):
        with self.lock:
            stamp = self.node.get_clock().now().to_msg()
            if self.current == 'PERCEPTION':
                target = TargetState()
                target.header.frame_id = 'camera_color_optical_frame'
                target.header.stamp = target.observation_stamp = stamp
                target.source, target.target_id = 'yolo', '0:7'
                target.status, target.position_valid = target.TRACKING, True
                target.position.z = target.horizontal_distance_m = 3.
                target.measurement_age_s = 0.
                self.publishers['target'].publish(target)
                owner = OwnerState(state='TRACKING' if self.claims else 'UNCLAIMED', target_id='0:7')
                owner.header.stamp = stamp
                self.publishers['owner'].publish(owner)
                alarm = FallAlarm(valid=True)
                alarm.header.stamp = stamp
                self.publishers['fall'].publish(alarm)
                cmd = TwistStamped()
                cmd.header.frame_id, cmd.header.stamp = 'base_link', stamp
                self.publishers['follow'].publish(cmd)
            elif self.current in ('NAVIGATION', 'MAPPING'):
                if self.current == 'MAPPING':
                    self.publishers['grid'].publish(OccupancyGrid())
                    self.publishers['cloud'].publish(PointCloud2())
                scan = LaserScan(range_min=.05, range_max=15., angle_min=-math.pi, angle_max=math.pi,
                                 angle_increment=math.pi/180, ranges=[math.inf]*360)
                scan.header.stamp, scan.header.frame_id = stamp, 'mid360_scan'
                self.publishers['scan'].publish(scan)
                self.publishers['lio'].publish(String(data=json.dumps(dict(
                    ok=not self.lio_fault, fault=self.lio_fault))))
                cmd = TwistStamped()
                cmd.header.frame_id, cmd.header.stamp = 'base_link', stamp
                cmd.twist.linear.x = self.nav_velocity
                if self.nav_velocity:
                    self.nav_commands.append(cmd)
                self.publishers['navigation'].publish(cmd)


class Scenario:
    def __init__(self, directory):
        self.probe = Node('switch_probe')
        self.modules = Modules(self.probe)
        self.guard = GuardProcess(ROOT, directory, self.probe)
        with patch('demo_motion.runtime_node.ModuleOwner', return_value=self.modules), \
                patch('demo_motion.runtime_node.GuardOwner', return_value=self.guard):
            self.runtime = RuntimeManager(parameter_overrides=params(project_root=str(ROOT)))
        self.pad = GamepadTeleop(parameter_overrides=params(
            follow_button=X, navigation_button=Y, high_gear_enabled=True, map_action_axis=6, save_map_axis=7,
            estop_service='/robot/estop'))
        self.announce = PhaseAnnouncements()
        self.velocities, self.requests, self.graph, self.spoken = [], [], [], []
        self.robot = {}
        self.probe.create_service(SayText, '/voice/say', self.say)
        self.probe.create_subscription(Twist, '/cmd_vel', self.velocities.append, 10)
        self.probe.create_subscription(TwistStamped, '/chassis/cmd_vel', self.requests.append, 10)
        self.probe.create_subscription(String, '/robot/state', self.robot_state, 10)
        self.joy = self.probe.create_publisher(Joy, '/joy', 10)
        self.hat = 0.
        self.buttons, self.linear = (), 0.
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.probe.create_timer(.01, self.sample_graph, clock=steady)
        self.probe.create_timer(.05, self.publish_joy, clock=steady)
        self.executor = MultiThreadedExecutor(num_threads=8)
        for node in (self.probe, self.runtime, self.pad, self.announce):
            self.executor.add_node(node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def sample_graph(self):
        self.graph.append((self.probe.count_publishers('/cmd_vel'),
                           self.probe.count_publishers('/control/state'),
                           self.probe.get_node_names().count('motion_guard')))

    def publish_joy(self):
        message = Joy(axes=[0., self.linear, 1., 0., 0., 1., self.hat, 0.],
                      buttons=[int(button in self.buttons) for button in range(11)])
        message.header.stamp = self.probe.get_clock().now().to_msg()
        self.joy.publish(message)

    def say(self, request, response):
        self.spoken.append(request.text)
        response.success, response.status = True, 'completed'
        return response

    def heard(self, expected):
        # Ordered subsequence: loading prompts may coalesce when a fake module starts at once.
        end = time.monotonic()+3.
        while expected[-1] not in self.spoken and time.monotonic() < end:
            time.sleep(.02)
        remaining = iter(self.spoken)
        assert all(text in remaining for text in expected), self.spoken
        assert not any('失败' in text or '异常' in text for text in self.spoken), self.spoken

    def robot_state(self, message):
        self.robot = json.loads(message.data)

    def press(self, *buttons, linear=0.):
        self.buttons, self.linear = buttons, linear
        time.sleep(.18)

    def until(self, predicate, timeout=12.):
        end = time.monotonic()+timeout
        while not predicate():
            assert time.monotonic() < end, (self.robot, self.runtime.control, self.graph[-5:])
            time.sleep(.02)

    def call(self, topic, typ, request):
        client = self.probe.create_client(typ, topic)
        assert client.wait_for_service(timeout_sec=3.), topic
        future = client.call_async(request)
        self.until(future.done, timeout=35.)
        self.probe.destroy_client(client)
        return future.result()

    def mode(self, mode, success=True):
        result = self.call('/robot/set_mode', SetRuntimeMode, SetRuntimeMode.Request(mode=mode))
        assert result.success is success, result.detail

    def state(self, mode, module, guard, source, previous_epoch=None):
        phase = 'IDLE' if mode == 'IDLE' else 'ACTIVE'
        expected = dict(mode=mode, phase=phase, module=module, guard=guard, source=source)
        self.until(lambda: all(self.robot.get(key) == value for key, value in expected.items()))
        self.until(lambda: self.graph[-1] == (1, 1, 1))
        assert self.guard.active()
        assert self.probe.count_publishers('/chassis/cmd_vel') == 1
        epoch = self.robot['authority_epoch']
        if source != 'none':
            self.until(lambda: self.runtime.control.get('authority_epoch') == epoch)
            assert self.runtime.control['authority_state'] == ('ARMED_FOLLOW' if source == 'follow' else 'ARMED_MANUAL')
        else:
            assert epoch is None and self.runtime.control['command_mode'] == 'IDLE'
        if previous_epoch is not None:
            assert epoch != previous_epoch
            result = self.call('/control/authorize', AuthorizeMotion, AuthorizeMotion.Request(
                mode=self.runtime.control['command_mode'], authority_epoch=previous_epoch))
            assert not result.success and 'Stale' in result.message, result.message
        self.until(lambda: len(self.velocities) >= 3)
        assert all(v.linear.x == 0. and v.angular.z == 0. for v in self.velocities[-3:])
        print(f'PASS {mode}: module={module} guard={guard} source={source}', flush=True)
        return epoch

    def map_actions(self):
        wheel = self.probe.create_publisher(Odometry, '/odom', 1)
        self.wheel_speed, self.wheel_silent = 0., False

        def feedback():
            m = Odometry()
            m.header.stamp = self.probe.get_clock().now().to_msg()
            m.twist.twist.linear.x = self.wheel_speed
            if not self.wheel_silent:
                wheel.publish(m)

        self.probe.create_timer(.05, feedback)
        self.state('IDLE', None, 'camera', 'none')
        self.until(self.runtime.stationary_disarmed)

        def hold(sign):
            self.hat = sign
            self.press(LB)
            time.sleep(1.1)
            self.hat = 0.
            self.press()

        hold(-1.)
        self.until(lambda: self.robot.get('detail') == 'mapping_ok', timeout=30.)
        self.state('IDLE', 'NAVIGATION', 'lidar', 'none')
        assert self.modules.starts == ['MAPPING']
        assert self.robot['mapping']
        self.mode('NAVIGATION', success=False)
        hold(-1.)
        assert self.modules.starts == ['MAPPING']
        folder = tempfile.mkdtemp()
        grid, cloud = Path(folder)/'grid.yaml', Path(folder)/'map.pcd'
        grid.write_text('grid')
        cloud.write_text('cloud')
        with patch.dict(os.environ, NAV_MAP=str(grid), NAV_CLOUD_MAP=str(cloud), XDG_STATE_HOME=folder):
            with patch.object(self.runtime, 'run_localization', side_effect=RuntimeError('ambiguous')):
                hold(1.)
                self.until(lambda: 'ambiguous' in self.robot.get('detail', ''))
                self.mode('NAVIGATION', success=False)
            with patch.object(self.runtime, 'run_localization') as search:
                hold(1.)
                self.until(lambda: self.robot.get('detail') == 'relocalization_ok')
                search.assert_called_once()
            # The second attempt used the module that the first one had loaded.
            assert self.modules.starts == ['MAPPING', 'NAVIGATION']
            self.operator_pose()
            self.loaded_module(grid)
            self.remembered_pose(str(grid), str(cloud))
            self.lost_lio(str(grid), str(cloud))
        self.state('IDLE', 'NAVIGATION', 'lidar', 'none')
        assert not self.robot['mapping']
        assert all(v.linear.x == v.angular.z == 0. for v in self.velocities)
        self.until(lambda: '定位成功，等待导航授权' in self.spoken)
        self.mode('IDLE')
        self.state('IDLE', None, 'camera', 'none')
        print('PASS mapping, repeated gesture, failed and successful relocalization stayed disarmed')

    def send_pose(self, frame='map'):
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        publisher = self.probe.create_publisher(PoseStamped, OPERATOR_POSE_TOPIC, latched)
        m = PoseStamped()
        m.header.frame_id, m.header.stamp = frame, self.probe.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y = 1.5, -2.
        m.pose.orientation.z, m.pose.orientation.w = math.sin(.25), math.cos(.25)
        publisher.publish(m)
        return publisher, m.header.stamp.sec*10**9+m.header.stamp.nanosec

    def worker(self, code):
        """Replace the localization process; keep every other process of the test real."""
        self.arguments = []

        def popen(args, **kwargs):
            self.arguments.append(args)
            self.worker_env = kwargs['env']
            self.child = subprocess.Popen([sys.executable, '-c', code], **kwargs)
            return self.child
        return patch('demo_motion.runtime_node.subprocess', SimpleNamespace(Popen=popen, PIPE=subprocess.PIPE))

    def operator_pose(self):
        relocalize = lambda: self.call('/robot/relocalize', Trigger, Trigger.Request())
        # A pose the runtime could not accept must not become a global search.
        publisher, _ = self.send_pose(frame='odom')
        self.until(lambda: self.runtime.count_publishers(OPERATOR_POSE_TOPIC) == 1)
        starts = len(self.modules.starts)
        result = relocalize()
        assert not result.success and result.message == 'operator_pose_not_received', result
        assert len(self.modules.starts) == starts
        self.probe.destroy_publisher(publisher)
        self.until(lambda: self.runtime.count_publishers(OPERATOR_POSE_TOPIC) == 0)
        # The sender disappears before the request: the runtime still hands the pose to the worker.
        publisher, stamp = self.send_pose()
        self.until(lambda: self.robot.get('operator_pose') == stamp)
        self.probe.destroy_publisher(publisher)
        self.until(lambda: self.runtime.count_publishers(OPERATOR_POSE_TOPIC) == 0)
        with self.worker('print("registration_not_confirmed"); raise SystemExit(1)'):
            result = relocalize()
        assert not result.success and result.message == 'registration_not_confirmed', result
        assert [round(float(v), 6) for v in self.arguments[0][4:]] == [1.5, -2., .5], self.arguments
        self.until(lambda: self.robot.get('localization_error') == 'registration_not_confirmed'
                   and self.robot['localization_required'] and self.robot['operator_pose'] is None)
        self.mode('NAVIGATION', success=False)
        # A stop names itself as the reason, and the consumed pose is not reused.
        with self.worker('import time; time.sleep(60)'):
            client = self.probe.create_client(Trigger, '/robot/relocalize')
            pending = client.call_async(Trigger.Request())
            self.until(lambda: self.arguments, timeout=30.)
            assert self.call('/robot/stop', Trigger, Trigger.Request()).success
            self.until(pending.done, timeout=30.)
        assert pending.result().message == 'cancelled_by_stop_request', pending.result()
        assert len(self.arguments[0]) == 4 and self.child.poll() is not None, self.arguments
        self.until(lambda: self.robot.get('localization_error') == 'cancelled_by_stop_request')
        with self.worker(''):
            assert relocalize().success
        self.until(lambda: self.robot.get('detail') == 'relocalization_ok'
                   and not self.robot['localization_required'] and not self.robot['localization_error'])
        # Loading navigation on the Jetson delayed wheel messages by 1.7 s: that is not motion.
        def during_localization(code, act):
            with self.worker(code):
                pending = self.probe.create_client(Trigger, '/robot/relocalize').call_async(Trigger.Request())
                self.until(lambda: self.arguments, timeout=30.)
                act()
                self.until(pending.done, timeout=30.)
            self.wheel_speed, self.wheel_silent = 0., False
            self.until(self.runtime.stationary_disarmed)
            return pending.result()

        def silence():
            self.wheel_silent = True
            time.sleep(1.7)
            assert not self.runtime.stationary_disarmed()  # the old check failed here
            self.wheel_silent = False

        result = during_localization('import time; time.sleep(3)', silence)
        assert result.success, result
        result = during_localization('import time; time.sleep(60)', lambda: setattr(self, 'wheel_speed', .05))
        assert not result.success and result.message == 'stationary_disarmed_required', result
        with self.worker(''):
            assert relocalize().success
        self.until(lambda: not self.robot['localization_required'])
        print('PASS held operator pose, reported worker failure, named interruption, late wheels and real motion')

    def loaded_module(self, grid):
        """Reuse a loaded navigation module, restart it only when that can help, preload it after boot."""
        starts = lambda: len(self.modules.starts)
        relocalize = lambda: self.call('/robot/relocalize', Trigger, Trigger.Request())
        guards, before = len(self.guard.starts), starts()
        with self.worker(''):
            assert relocalize().success
        assert starts() == before and len(self.guard.starts) == guards
        assert float(self.worker_env['NAV_READY_TIMEOUT_S']) <= 75.
        self.runtime.module_started -= 1000.  # long since running: a short wait is enough
        with self.worker('import os; raise SystemExit(os.environ["NAV_READY_TIMEOUT_S"] != "15.0")'):
            assert relocalize().success
        assert starts() == before
        # Not confirmed on the loaded module (carried vehicle): one restart, then success.
        flag = Path(tempfile.mkdtemp())/'tried'
        code = (f'import pathlib; p = pathlib.Path({str(flag)!r})\n'
                'if not p.exists(): p.touch(); print("registration_not_confirmed"); raise SystemExit(1)')
        with self.worker(code):
            result = relocalize()
        assert result.success and starts() == before+1 and len(self.arguments) == 2, result
        # A second failure is final, and a restart is not tried for a reason it cannot cure.
        with self.worker('print("registration_not_confirmed"); raise SystemExit(1)'):
            result = relocalize()
        assert not result.success and starts() == before+2 and len(self.arguments) == 2, result
        with self.worker('print("ambiguous_global_match"); raise SystemExit(1)'):
            result = relocalize()
        assert not result.success and starts() == before+2 and len(self.arguments) == 1, result
        # Another or edited map is loaded by a restart.
        grid.write_text('edited grid')
        with self.worker(''):
            assert relocalize().success
        assert starts() == before+3
        # Preload: idle, disarmed, no position, no camera guard left.
        self.mode('IDLE')
        self.state('IDLE', None, 'camera', 'none')
        before = starts()
        self.runtime.preload(self.runtime.sequence)  # off by default
        assert starts() == before
        self.runtime.preload_navigation = True
        self.runtime.preload(self.runtime.sequence-1)  # a request came first
        assert starts() == before
        self.runtime.preload(self.runtime.sequence)
        self.state('IDLE', 'NAVIGATION', 'lidar', 'none')
        assert starts() == before+1 and self.robot['localization_required'] and not self.robot['detail']
        assert self.runtime.control['authority_state'] == 'DISARMED'
        self.mode('NAVIGATION', success=False)
        with self.worker(''):
            assert relocalize().success
        assert starts() == before+1
        # A gamepad takeover interrupts a preload at once.
        self.mode('IDLE')
        self.state('IDLE', None, 'camera', 'none')
        self.guard.release_start.clear()
        self.guard.in_gap.clear()
        self.guard.delay_lidar_start = True
        loading = threading.Thread(target=self.runtime.preload, args=(self.runtime.sequence,))
        loading.start()
        self.until(self.guard.in_gap.is_set)
        client = self.probe.create_client(SetRuntimeMode, '/robot/set_mode')
        pending = client.call_async(SetRuntimeMode.Request(mode='ROS_CONTROL'))
        time.sleep(.3)
        self.guard.release_start.set()
        self.guard.delay_lidar_start = False
        self.until(pending.done, timeout=30.)
        loading.join(10.)
        assert pending.result().success and not loading.is_alive(), pending.result()
        assert self.robot['mode'] == 'ROS_CONTROL' or self.runtime.mode == 'ROS_CONTROL'
        self.mode('IDLE')
        self.state('IDLE', None, 'camera', 'none')
        self.runtime.preload_navigation = False
        with self.worker(''):
            assert relocalize().success
        self.until(lambda: self.robot.get('detail') == 'relocalization_ok')
        print('PASS loaded navigation is reused, restarted once when that helps, and preloaded disarmed')

    def remembered_pose(self, grid, cloud):
        path, key = last_pose.default_path(), last_pose.map_key(grid, cloud)
        self.mode('IDLE')  # unloads the module, so the position is unknown again
        self.until(lambda: self.robot['localization_required'] and not self.robot['last_pose'])
        starts = len(self.modules.starts)

        def navigate():
            return self.call('/robot/set_mode', SetRuntimeMode, SetRuntimeMode.Request(mode='NAVIGATION'))

        result = navigate()
        assert not result.success and result.detail == 'relocalization_required', result
        assert len(self.modules.starts) == starts
        self.until(lambda: '还没有定位，请先在网页上指定位置' in self.spoken)
        # It moved after the pose was written: the pose is not confirmed, dropped, and not retried.
        last_pose.save(path, key, (1., 2., .5))
        self.until(lambda: self.robot['last_pose'])
        with self.worker('print("registration_not_confirmed"); raise SystemExit(1)'):
            result = navigate()
            assert not result.success and result.detail == 'relocalizing_from_last_pose', result
            self.until(lambda: self.robot['localization_error'] == 'registration_not_confirmed', timeout=30.)
        assert [float(v) for v in self.arguments[0][4:]] == [1., 2., .5], self.arguments
        assert (self.worker_env['NAV_MAP'], self.worker_env['NAV_CLOUD_MAP']) == (grid, cloud)
        self.until(lambda: not self.robot['last_pose'])
        assert not path.exists() and navigate().detail == 'relocalization_required'
        # Confirmed: still disarmed, and only the next request authorizes.
        last_pose.save(path, key, (1., 2., .5))
        with self.worker(''):
            assert navigate().detail == 'relocalizing_from_last_pose'
            self.until(lambda: self.robot['detail'] == 'relocalization_ok', timeout=30.)
        self.state('IDLE', 'NAVIGATION', 'lidar', 'none')
        self.mode('NAVIGATION')
        self.state('NAVIGATION', 'NAVIGATION', 'lidar', 'navigation')
        self.mode('IDLE')
        # Driving without a localization forgets the pose, short of that it is kept.
        self.until(lambda: self.robot['last_pose'])
        self.runtime.travel = .2
        time.sleep(1.5)
        assert path.exists() and self.robot['last_pose']
        self.runtime.travel = .4
        self.until(lambda: not self.robot['last_pose'])
        assert not path.exists()
        with self.worker(''):
            assert self.call('/robot/relocalize', Trigger, Trigger.Request()).success
        print('PASS remembered pose: confirmed only, never authorizes, dropped after moving')

    def lost_lio(self, grid, cloud):
        path, key = last_pose.default_path(), last_pose.map_key(grid, cloud)
        starts = lambda: len(self.modules.starts)
        jump = lambda: setattr(self.modules, 'lio_fault', 'lio_pose_jump')

        def localized():
            last_pose.save(path, key, (1., 2., .5))
            self.until(lambda: self.robot['last_pose'] and not self.robot['localization_required'])

        def recovered(before):
            self.until(lambda: starts() == before+1 and self.robot['detail'] == 'relocalization_ok', timeout=30.)
            self.state('IDLE', 'NAVIGATION', 'lidar', 'none')
            assert self.runtime.control['authority_state'] == 'DISARMED'
            assert len(self.arguments) == 1  # no attempt on the lost process first
            assert [float(v) for v in self.arguments[0][4:]] == [1., 2., .5], self.arguments

        # Off by default: the operator's own request restarts the lost process at once.
        localized()
        jump()
        before = starts()
        time.sleep(3.5)
        assert starts() == before and not self.robot['auto_relocalize']
        with self.worker(''):
            assert self.call('/robot/relocalize', Trigger, Trigger.Request()).success
        assert starts() == before+1 and len(self.arguments) == 1
        self.runtime.auto_relocalize = True
        # Never while rolling or driven by hand; once it stands, recovery ends disarmed.
        localized()
        self.mode('ROS_CONTROL')
        before = starts()
        with self.worker(''):
            jump()
            time.sleep(3.5)
            assert starts() == before and self.robot['mode'] == 'ROS_CONTROL'
            self.wheel_speed = .05
            self.mode('NAVIGATION')
            time.sleep(3.5)
            assert starts() == before and self.robot['mode'] == 'NAVIGATION'
            self.runtime.travel = 0.
            self.wheel_speed = 0.
            recovered(before)
        # A latched ESTOP is respected; recovery waits for the operator's reset.
        localized()
        before = starts()
        with self.worker(''):
            assert self.call('/robot/estop', Trigger, Trigger.Request()).success
            jump()
            time.sleep(3.5)
            assert starts() == before and self.runtime.control['authority_state'] == 'ESTOP'
            assert self.call('/control/reset_estop', Trigger, Trigger.Request()).success
            recovered(before)
        # A failure is reported and not repeated.
        localized()
        before = starts()
        with self.worker('print("ambiguous_global_match"); raise SystemExit(1)'):
            jump()
            self.until(lambda: self.robot['localization_error'] == 'ambiguous_global_match', timeout=30.)
            jump()
            time.sleep(3.5)
            assert starts() == before+1 and len(self.arguments) == 1 and self.robot['localization_required']
        with self.worker(''):
            assert self.call('/robot/relocalize', Trigger, Trigger.Request()).success
        # Three runs within the period: the fourth loss is left to the operator.
        localized()
        before = starts()
        jump()
        time.sleep(3.5)
        assert starts() == before and not self.robot['auto_relocalize'], self.robot
        with self.worker(''):
            assert self.call('/robot/relocalize', Trigger, Trigger.Request()).success
        self.runtime.auto_relocalize = False
        print('PASS lost Point-LIO: restarted and localized only when still, disarmed, bounded, off by default')

    def sequence(self):
        self.state('IDLE', None, 'camera', 'none')
        self.press(LB, X)
        self.press()
        epoch = self.state('FOLLOW', 'PERCEPTION', 'camera', 'follow')
        self.press(LB, START)
        self.press()
        epoch = self.state('ROS_CONTROL', 'PERCEPTION', 'camera', 'manual', epoch)
        self.press(LB, X)
        self.press()
        epoch = self.state('FOLLOW', 'PERCEPTION', 'camera', 'follow', epoch)
        assert self.modules.claims == 1
        assert self.modules.starts == ['PERCEPTION'] and len(self.guard.starts) == 1
        self.press(LB, Y)
        self.press()
        epoch = self.state('NAVIGATION', 'NAVIGATION', 'lidar', 'navigation', epoch)
        self.press(LB, START)
        self.press()
        epoch = self.state('ROS_CONTROL', 'NAVIGATION', 'lidar', 'manual', epoch)
        assert all(v.linear.x == 0. and v.angular.z == 0. for v in self.velocities)
        self.press(LB, RB)
        self.press(LB, linear=1.)
        self.until(lambda: math.isclose(self.velocities[-1].linear.x, .2))
        self.press(LB, linear=-1.)
        self.until(lambda: math.isclose(self.velocities[-1].linear.x, -.1))
        self.press(LB)
        self.until(lambda: all(v.linear.x == 0. for v in self.velocities[-3:]))
        stopped = len(self.velocities)
        self.press(LB, Y)
        self.press()
        epoch = self.state('NAVIGATION', 'NAVIGATION', 'lidar', 'navigation', epoch)
        assert self.modules.starts == ['PERCEPTION', 'NAVIGATION'] and len(self.guard.starts) == 2
        self.press(B)
        self.press()
        self.state('IDLE', 'NAVIGATION', 'lidar', 'none', epoch)
        assert self.modules.cancels >= 3
        self.mode('IDLE')
        self.state('IDLE', None, 'camera', 'none')
        assert [profile for profile, _ in self.guard.starts] == ['camera', 'lidar', 'camera']
        assert all(v.linear.x == 0. and v.angular.z == 0. for v in self.velocities[stopped:])
        assert all(max(counts) <= 1 for counts in self.graph)
        # '跟随已暂停' on takeover may coalesce into the next state; the outcomes may not.
        self.heard(['开始跟随', '手柄已接管', '开始跟随', '导航已就绪', '手柄已接管', '导航已就绪', '已停车'])
        # Camera guard starts (boot, return from navigation) must not claim a paused follow.
        assert '跟随已暂停' not in self.spoken[:self.spoken.index('开始跟随')], self.spoken
        assert self.spoken[-1] == '已停车', self.spoken
        print('PASS transition graph, stale epochs, retained modules, lidar high-gear limits; spoken: '
              + ' / '.join(self.spoken), flush=True)

    def failures(self):
        self.mode('NAVIGATION')
        self.state('NAVIGATION', 'NAVIGATION', 'lidar', 'navigation')
        self.modules.nav_velocity = .08
        self.until(lambda: self.velocities[-1].linear.x == .08)
        forwarded = next(request for request in reversed(self.requests) if request.twist.linear.x == .08)
        assert forwarded in self.modules.nav_commands, 'navigation envelope and time stamp were modified'
        rogue = self.probe.create_publisher(TwistStamped, NAV_REQUEST, 10)
        self.until(lambda: self.probe.count_publishers(NAV_REQUEST) == 2)
        rogue.publish(TwistStamped())
        self.until(lambda: self.robot.get('phase') == 'IDLE' and
                   self.robot.get('detail') == 'navigation_publisher_conflict')
        self.probe.destroy_publisher(rogue)
        self.until(lambda: all(v.linear.x == 0. for v in self.velocities[-3:]))
        self.mode('ROS_CONTROL')
        self.state('ROS_CONTROL', 'NAVIGATION', 'lidar', 'manual')
        self.modules.stop()
        self.until(lambda: self.robot.get('phase') == 'ERROR' and
                   self.robot.get('detail') == 'guard_fault_requires_explicit_reset')
        assert self.runtime.control['authority_state'] == 'FAULT'
        assert self.robot['module'] is None and self.robot['guard'] == 'lidar'
        assert all(v.linear.x == 0. for v in self.velocities[-3:])
        self.mode('IDLE', success=False)
        assert self.call('/control/reset_fault', Trigger, Trigger.Request()).success
        self.mode('IDLE')
        self.state('IDLE', None, 'camera', 'none')

        # A write error leaves ESTOP latched in the current guard. Replacing that
        # process would lose the latch unless the persistent record exists.
        blocked_latch = self.guard.state/'roscar/estop.tmp'
        blocked_latch.mkdir(parents=True)
        guard_count = len(self.guard.starts)
        try:
            response = self.call('/robot/estop', Trigger, Trigger.Request())
            assert not response.success, response.message
            self.state('IDLE', None, 'camera', 'none')
            self.mode('NAVIGATION', success=False)
            assert len(self.guard.starts) == guard_count
            assert self.runtime.control['authority_state'] == 'ESTOP'
            assert self.runtime.detail == 'guard_estop_latch_not_persisted'
        finally:
            blocked_latch.rmdir()
        assert self.call('/control/reset_estop', Trigger, Trigger.Request()).success
        self.until(lambda: self.runtime.control.get('authority_state') == 'DISARMED')

        # BACK during the intentional gap must be delivered after guard discovery,
        # with the pending NAVIGATION request canceled before it can arm.
        self.guard.delay_lidar_start = True
        client = self.probe.create_client(SetRuntimeMode, '/robot/set_mode')
        assert client.wait_for_service(timeout_sec=3.)
        pending = client.call_async(SetRuntimeMode.Request(mode='NAVIGATION'))
        try:
            self.until(self.guard.in_gap.is_set)
            assert self.probe.count_publishers('/cmd_vel') == 0
            self.press(BACK)
            self.until(lambda: self.runtime.estop_pending)
        finally:
            self.guard.release_start.set()
            self.guard.delay_lidar_start = False
        self.press()
        self.until(pending.done)
        assert not pending.result().success
        self.probe.destroy_client(client)
        self.state('IDLE', None, 'camera', 'none')
        assert self.runtime.control['authority_state'] == 'ESTOP'
        assert json.loads((self.guard.state/'roscar/estop.json').read_text()) == {'estop': True}
        self.mode('NAVIGATION', success=False)
        self.state('IDLE', 'NAVIGATION', 'lidar', 'none')
        assert self.runtime.control['authority_state'] == 'ESTOP'
        guard_count = len(self.guard.starts)
        self.guard.terminate(signal.SIGKILL)
        self.until(lambda: self.robot.get('phase') == 'ERROR')
        self.mode('ROS_CONTROL', success=False)
        assert len(self.guard.starts) == guard_count and self.robot.get('authority_epoch') is None
        assert all(max(counts) <= 1 for counts in self.graph)
        print('PASS verbatim navigation requests, publisher conflict, retained-module exit, '
              'persistent ESTOP and unexpected guard exit', flush=True)

    def close(self):
        self.runtime.close()
        self.executor.shutdown(timeout_sec=5.)
        self.thread.join(timeout=5.)
        for node in (self.announce, self.pad, self.runtime, self.probe):
            node.destroy_node()


def main():
    assert os.environ.get('ROS_DOMAIN_ID') == DOMAIN and os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    # The Linux monotonic clock is shared across processes. ROS /clock delivery skew
    # would make a valid producer appear to stamp requests in the guard's future.
    # The existing gamepad regression separately exercises timestamp rollback.
    with patch.object(Node, 'get_clock', return_value=Clock(clock_type=ClockType.STEADY_TIME)):
        if sys.argv[1:] and sys.argv[1] == '--guard-process':
            from motion_guard.node import main as guard_main
            guard_main(args=sys.argv[2:])
            return
        rclpy.init()
        try:
            with tempfile.TemporaryDirectory(prefix='roscar-switch-') as directory:
                scenario = Scenario(Path(directory))
                try:
                    if '--map-actions' in sys.argv:
                        scenario.map_actions()
                    else:
                        # Without a map the navigation module would be a mapping session.
                        with patch.dict(os.environ, NAV_MAP='/nonexistent.yaml'):
                            scenario.sequence()
                            scenario.failures()
                finally:
                    scenario.close()
        finally:
            rclpy.shutdown()


if __name__ == '__main__':
    main()
