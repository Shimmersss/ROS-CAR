"""Resident demo facade: one heavy mode, one velocity gateway, voice stays resident."""
import json
import math
import os
import re
import subprocess
import sys
import threading
import time
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import PointCloud2
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger
from roscar_interfaces.msg import VoiceCommand
from roscar_interfaces.srv import SetControlMode, AuthorizeMotion
from person_interfaces.msg import OwnerState
from person_interfaces.srv import ClaimOwner
from demo_interfaces.srv import SetRuntimeMode, CaptureFace
from capture_task_interfaces.action import CaptureTask
from capture_task_interfaces.srv import RunCapture, RunInspection, CancelCapture
from capture_task.api_logic import request_goal, service_timeout
from capture_task.catalog import Catalog
from ament_index_python.packages import get_package_share_directory
from .runtime import GuardOwner, ModuleOwner, CAPTURE_MODES, disturbed, validate_mode, manual_command
from .switching import SOURCE, plan
from navigation_bringup import last_pose

NAV_REQUEST = '/navigation/cmd_vel_request'
LOCALIZATION_WORKER_S = 125.
NAV_START_S = 75.  # longest Nav2 activation after a module start
RELOCALIZE_LIMIT_S = 170.  # both attempts together; the console gives up after 180 s
# Failures a module restart can cure: Point-LIO may have lost the vehicle, e.g. when it was carried.
RESTART_HELPS = frozenset(('registration_not_confirmed', 'navigation_not_ready', 'localization_inputs_missing',
                           'global_search_timeout', 'vehicle_or_authority_changed', 'weak_global_match'))
# The operator's pose is held here, not by the sender, so a dropped console link cannot lose it.
# One relocalization consumes it; an unused pose expires.
OPERATOR_POSE_TOPIC = '/navigation/operator_pose'
OPERATOR_POSE_HOLD_S = 10.
# Wheel travel after which the remembered pose is dropped: without a confirmed localization, and
# with one that has stopped updating the file (it is normally rewritten every 0.5 s while driving).
LOST_TRAVEL_M = .3
STALE_TRAVEL_M = 1.
# Point-LIO that lost the vehicle never recovers by itself. Restart it and localize from the last
# pose once the wheels stood still this long; give up after this many runs within the period.
LIO_STILL_S = 2.
LIO_RECOVERIES, LIO_RECOVERY_PERIOD_S = 3, 600.
# Must equal motion_guard.node.MANUAL_FRAME: the lidar guard skips its scan checks for it.
MANUAL_FRAME = 'base_link_manual'


class RuntimeManager(Node):
    def __init__(self, **kwargs):
        super().__init__('demo_runtime_manager', **kwargs)
        self.root = self.declare_parameter('project_root', '').value
        self.nav_turn_radius = self.declare_parameter(
            'nav_min_turn_radius_m', .4, ParameterDescriptor(read_only=True)).value
        if not math.isfinite(self.nav_turn_radius) or not .1 <= self.nav_turn_radius <= 5.:
            raise ValueError('Navigation turn radius must be within [0.1, 5] m')
        # Gamepad commands under the lidar guard carry MANUAL_FRAME (scan checks skipped there).
        self.manual_override = self.declare_parameter(
            'manual_override', False, ParameterDescriptor(read_only=True)).value
        self.module = ModuleOwner(self.root)
        self.guard = GuardOwner(self.root)
        self.module_name = self.guard_profile = None
        self.loaded_map, self.module_started = None, -math.inf  # what the navigation module runs with
        self.guard_failed = False
        self.estop_pending = False
        self.epoch = None
        self.owner, self.owner_at = None, 0.
        self.mode, self.phase, self.detail = 'IDLE', 'BOOTING', ''
        self.control, self.control_at = {}, 0.
        self.capture_state, self.capture_at = {}, 0.
        self.sequence = 0
        self.gate = threading.RLock()
        self.operation = threading.Lock()
        self.closing = False
        self.capture_handle = None
        self.capture_cancel_future = None
        self.capture_task_id = ''
        self.manual, self.manual_at = None, 0.
        self.manual_since_ros = float('inf')
        self.stop_pending = False
        self.preparing_map = False
        self.mapping = False
        self.map_at = self.cloud_at = -math.inf
        # A saved-map navigation module always starts without a position.
        self.preload_navigation = self.declare_parameter(
            'preload_navigation', False, ParameterDescriptor(read_only=True)).value
        self.auto_relocalize = self.declare_parameter(
            'auto_relocalize', False, ParameterDescriptor(read_only=True)).value
        self.lio_fault, self.lio_fault_at = '', -math.inf
        self.lio_recoveries = []  # monotonic start times
        self.localization_required = self.saved_map()
        self.localization_error = ''
        self.last_pose = None  # ((x, y, yaw), stamp_ns) remembered on the selected map
        self.travel = 0.  # wheel travel since that pose was written
        self.held_pose = None  # (stamp_ns, x, y, yaw, monotonic receive time), not used yet
        self.relocalize_pose = None  # consumed by the running relocalization
        self.cancel_reasons = {}  # superseded ticket -> what superseded it
        self.stationary_since, self.wheel_at = None, -math.inf
        self.wheel_motion = 0, (0., 0.)  # moving wheel messages so far, last wheel position
        self.group = ReentrantCallbackGroup()
        self.set_control = self.create_client(SetControlMode, '/control/set_mode', callback_group=self.group)
        self.arm = self.create_client(AuthorizeMotion, '/control/authorize', callback_group=self.group)
        self.stop_control = self.create_client(Trigger, '/control/stop', callback_group=self.group)
        self.cancel_goal = self.create_client(Trigger, '/navigation/cancel_goal', callback_group=self.group)
        self.estop_control = self.create_client(Trigger, '/control/estop', callback_group=self.group)
        self.claim = self.create_client(ClaimOwner, '/perception/claim_owner', callback_group=self.group)
        self.capture = ActionClient(self, CaptureTask, '/capture_task/run', callback_group=self.group)
        self.catalog = Catalog.load(str(Path(get_package_share_directory('capture_task'))/'config/tasks.yaml'))
        self.follow_pub = self.create_publisher(TwistStamped, '/control/cmd_vel_request', 1)
        self.external_pub = self.create_publisher(TwistStamped, '/chassis/cmd_vel', 1)
        self.state_pub = self.create_publisher(String, '/robot/state', 10)
        for topic, callback, typ in [('/control/state', self.on_control, String),
                                     ('/capture_task/state', self.on_capture, String),
                                     ('/navigation/lio_state', self.on_lio, String),
                                     ('/demo/follow_request', self.on_follow, TwistStamped),
                                     ('/demo/relative_request', self.on_relative, TwistStamped),
                                     (NAV_REQUEST, self.on_navigation, TwistStamped),
                                     ('/perception/owner_state', self.on_owner, OwnerState),
                                     ('/robot/cmd_vel', self.on_manual, TwistStamped),
                                     ('/voice/command', self.on_voice, VoiceCommand)]:
            self.create_subscription(typ, topic, callback, 10, callback_group=self.group)
        self.create_subscription(Odometry, '/odom', self.on_wheel, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, OPERATOR_POSE_TOPIC, self.on_operator_pose,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                                 callback_group=self.group)
        self.save_map = self.create_client(Trigger, '/navigation/save_map', callback_group=self.group)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos_profile_sensor_data, raw=True)
        self.create_subscription(PointCloud2, '/navigation/lio_cloud', self.on_cloud, qos_profile_sensor_data, raw=True)
        self.create_service(Trigger, '/robot/new_map', self.new_map, callback_group=self.group)
        self.create_service(Trigger, '/robot/relocalize', self.relocalize, callback_group=self.group)
        self.create_service(SetRuntimeMode, '/robot/set_mode', self.set_mode, callback_group=self.group)
        self.create_service(Trigger, '/robot/estop', self.estop, callback_group=self.group)
        self.create_service(Trigger, '/robot/stop', self.stop, callback_group=self.group)
        self.create_service(Trigger, '/follow/start', self.follow_start, callback_group=self.group)
        self.create_service(Trigger, '/follow/stop', self.stop, callback_group=self.group)
        self.create_service(CaptureFace, '/face/capture', self.collect_face, callback_group=self.group)
        self.create_service(RunCapture, '/capture/face', self.face, callback_group=self.group)
        for prefix in ('/capture/cancel', '/inspect/cancel'):
            self.create_service(CancelCapture, prefix, self.cancel_capture, callback_group=self.group)
        for kind in ('face', 'pcb', 'helmet', 'tongue'):
            self.create_service(RunInspection, '/inspect/'+kind,
                                lambda req, res, kind=kind: self.inspect(kind, req, res), callback_group=self.group)
        self.timer = self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.monitor = self.create_timer(1., self.watch, callback_group=self.group,
                                         clock=Clock(clock_type=ClockType.STEADY_TIME))
        # Never pick up a module or authorization left over from a previous core process.
        threading.Thread(target=self.boot, daemon=True).start()

    @staticmethod
    def decode(message):
        try:
            value = json.loads(message.data)
            return value if isinstance(value, dict) else {}
        except (ValueError, TypeError):
            return {}

    def fresh_control(self):
        return time.monotonic()-self.control_at < .5

    def on_control(self, message):
        with self.gate:
            self.control, self.control_at = self.decode(message), time.monotonic()
            if self.phase != 'ACTIVE' or self.epoch is None:
                return
            if self.control.get('command_mode') == 'IDLE':
                self.request_stop('control_stopped')
            elif self.control.get('authority_epoch') != self.epoch:
                # A target-only FOLLOW fault needs fresh requests in order to recover.
                # Keep passing those requests to the guard while it owns recovery.
                if self.mode == 'FOLLOW' and self.control.get('command_mode') == 'FOLLOW':
                    if (self.control.get('authority_reason') == 'target_recovered'
                            and self.control.get('authority_epoch') == self.epoch + 2):
                        self.epoch = self.control['authority_epoch']
                        return
                    if (self.control.get('target_recovery_pending')
                            and self.control.get('authority_epoch') == self.epoch + 1):
                        return
                self.request_stop('authority_changed')

    def on_lio(self, message):
        with self.gate:
            self.lio_fault, self.lio_fault_at = str(self.decode(message).get('fault') or ''), time.monotonic()

    def lio_lost(self):
        """A latched Point-LIO fault of the running navigation module: only a restart clears it."""
        return (self.module_name == 'NAVIGATION' and bool(self.lio_fault)
                and time.monotonic()-self.lio_fault_at < 3.)

    def recoveries_left(self):
        now = time.monotonic()
        self.lio_recoveries = [t for t in self.lio_recoveries if now-t < LIO_RECOVERY_PERIOD_S]
        return self.auto_relocalize and len(self.lio_recoveries) < LIO_RECOVERIES

    def on_map(self, raw):
        self.map_at = time.monotonic()

    def on_cloud(self, raw):
        self.cloud_at = time.monotonic()

    def on_operator_pose(self, message):
        p, q = message.pose.position, message.pose.orientation
        stamp = message.header.stamp.sec*10**9 + message.header.stamp.nanosec
        age = self.get_clock().now().nanoseconds - stamp
        heading = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        valid = (message.header.frame_id == 'map' and 0 <= age <= OPERATOR_POSE_HOLD_S*1e9
                 and all(map(math.isfinite, (p.x, p.y, heading))))
        if not valid:
            self.get_logger().warning('Rejected stale or invalid operator pose')
        with self.gate:
            self.held_pose = (stamp, p.x, p.y, heading, time.monotonic()) if valid else None

    @staticmethod
    def saved_map():
        return all(os.environ.get(k) for k in ('NAV_MAP', 'NAV_CLOUD_MAP'))

    def read_last_pose(self):
        found = None
        if self.saved_map():
            try:
                found = last_pose.load(last_pose.default_path(), last_pose.map_key(*last_pose.current_map()))
            except (OSError, ValueError, KeyError, TypeError):
                pass
        with self.gate:
            if found and (self.last_pose is None or found[1] != self.last_pose[1]):
                self.travel = 0.
            elif found and self.travel > (LOST_TRAVEL_M if self.localization_required else STALE_TRAVEL_M):
                last_pose.discard(last_pose.default_path())
                self.get_logger().info(f'Forgot the last pose after {self.travel:.2f} m without localization')
                found = None
            self.last_pose = found
        return found

    def current_pose(self):
        held = self.held_pose
        return held if held and time.monotonic()-held[4] <= OPERATOR_POSE_HOLD_S else None

    def on_wheel(self, message):
        now = time.monotonic()
        v = message.twist.twist
        stamp = message.header.stamp
        age = (self.get_clock().now().nanoseconds - stamp.sec*10**9 - stamp.nanosec)*1e-9
        with self.gate:
            still = abs(v.linear.x) <= .005 and abs(v.angular.z) <= .03
            p = message.pose.pose.position
            self.wheel_motion = self.wheel_motion[0] + (not still), (p.x, p.y)
            if not (0 <= age <= .3 and still):
                self.stationary_since = None
            elif self.stationary_since is None or now-self.wheel_at > .3:
                self.stationary_since = now
            if now-self.wheel_at <= .3 and abs(v.linear.x) > .005:
                self.travel += abs(v.linear.x)*(now-self.wheel_at)
            self.wheel_at = now

    def stationary_disarmed(self):
        now = time.monotonic()
        return (self.fresh_control() and self.control.get('authority_state') == 'DISARMED'
                and self.control.get('command_mode') == 'IDLE' and self.count_publishers('/odom') == 1
                and self.stationary_since is not None and now-self.stationary_since >= .5
                and now-self.wheel_at < .3)

    def require_undisturbed(self, before):
        if disturbed(before, self.wheel_motion, self.control):
            raise RuntimeError('stationary_disarmed_required')

    def on_owner(self, message):
        self.owner, self.owner_at = message, time.monotonic()

    def on_capture(self, message):
        self.capture_state, self.capture_at = self.decode(message), time.monotonic()

    def check(self, ticket):
        if self.closing or (ticket is not None and ticket != self.sequence) or not rclpy.ok(context=self.context):
            raise RuntimeError('cancelled')

    def wait(self, future, ticket, seconds=3.):
        end = time.monotonic()+seconds
        while not future.done():
            self.check(ticket)
            if time.monotonic() >= end:
                raise RuntimeError('interface_timeout')
            time.sleep(.02)
        self.check(ticket)
        return future.result()

    def call(self, client, request, ticket):
        if not client.service_is_ready():
            raise RuntimeError('interface_unavailable:'+client.srv_name)
        # Dispatch and STOP use the same gate. An obsolete operation cannot send a late arm.
        with self.gate:
            self.check(ticket)
            future = client.call_async(request)
        return self.wait(future, ticket)

    def cancel_owned(self):
        handle = self.capture_handle
        if (handle is not None and handle.accepted and handle.status not in (4, 5, 6)
                and self.capture_cancel_future is None):
            self.capture_cancel_future = handle.cancel_goal_async()

    def ticket(self, reason):
        with self.gate:
            self.cancel_reasons[self.sequence] = reason
            self.cancel_reasons.pop(self.sequence-16, None)
            self.sequence += 1
            self.phase = 'STOPPING'
            self.epoch = None
            self.manual = None
            if rclpy.ok(context=self.context):
                self.follow_pub.publish(self.zero())
                self.external_pub.publish(self.zero())
                if self.stop_control.service_is_ready():
                    self.stop_control.call_async(Trigger.Request())
                self.cancel_owned()
            return self.sequence

    def until(self, condition, ticket, seconds, reason):
        end = time.monotonic()+seconds
        while not condition():
            self.check(ticket)
            if time.monotonic() >= end:
                raise RuntimeError(reason() if callable(reason) else reason)
            time.sleep(.05)
        self.check(ticket)

    def zero_and_stop(self, ticket):
        result = self.call(self.stop_control, Trigger.Request(), ticket)
        if not result.success:
            raise RuntimeError('stop_failed')
        stopped_at = time.monotonic()
        self.until(lambda: self.fresh_control() and self.control_at > stopped_at and
                   self.control.get('command_mode') == 'IDLE', ticket, 5., 'guard_not_idle')
        if (self.cancel_goal.service_is_ready() and
                not self.call(self.cancel_goal, Trigger.Request(), ticket).success):
            raise RuntimeError('goal_cancel_failed')

    def stop_module(self, ticket):
        previous = self.module_name
        self.module.stop()
        self.mapping = False
        self.module_name = None
        if previous == 'NAVIGATION' and self.saved_map():
            self.localization_required = True
        self.owner, self.owner_at = None, 0.
        topics = (NAV_REQUEST, '/scan') if previous == 'NAVIGATION' else (
            '/camera/color/image_raw', '/perception/person_states', '/perception/target_state')
        self.until(lambda: self.fresh_control() and not self.control.get('task_hold', {}).get('active')
                   and all(self.count_publishers(topic) == 0 for topic in topics),
                   ticket, 30., 'old_resources_not_released')

    def wait_for_module(self, mode, ticket):
        if mode == 'PERCEPTION':
            self.until(lambda: self.count_publishers('/perception/target_state') == 1 and
                       self.claim.service_is_ready(), ticket, 50., 'perception_start_timeout')
        elif mode == 'NAVIGATION':
            self.until(lambda: self.count_publishers(NAV_REQUEST) == 1 and self.cancel_goal.service_is_ready(),
                       ticket, 30., 'navigation_start_timeout')
        elif mode in CAPTURE_MODES:
            self.until(lambda: self.capture.server_is_ready() and
                       time.monotonic()-self.capture_at < 1. and
                       self.capture_state.get('camera_ok') and self.capture_state.get('tts_ok') and
                       self.capture_state.get('task_mode') == ('face' if mode=='FACE_UPLOAD' else mode.lower()) and
                       self.capture_state.get('pipeline_mode') == ('collect' if mode=='FACE' else 'upload' if mode=='FACE_UPLOAD' else 'infer'),
                       ticket, 30., 'capture_start_timeout')
        elif mode == 'RELATIVE':
            self.until(lambda: self.count_publishers('/demo/relative_request') == 1,
                       ticket, 10., 'relative_start_timeout')

    def claim_owner(self, target_id, ticket):
        end = time.monotonic()+20.
        while True:
            owner = self.owner
            if (owner is not None and time.monotonic()-self.owner_at < .5
                    and owner.state in ('TRACKING', 'LOST')):
                if not target_id or owner.target_id == target_id:
                    return
                raise RuntimeError('owner_reserved_for_another_target')
            result = self.call(self.claim, ClaimOwner.Request(target_id=target_id), ticket)
            if result.success:
                return
            if time.monotonic() >= end:
                raise RuntimeError('owner_claim_failed:'+result.message)
            time.sleep(.2)

    def authorize(self, control_mode, ticket):
        if not self.guard_publishers(1) or not self.guard.active():
            raise RuntimeError('guard_lost_or_conflict')
        result = self.call(self.set_control, SetControlMode.Request(mode=control_mode), ticket)
        if not result.success:
            raise RuntimeError(result.message)
        epoch = result.authority_epoch
        self.until(lambda: self.fresh_control() and self.control.get('authority_epoch') == epoch
                   and self.control.get('ready'), ticket, 8.,
                   lambda: 'motion_not_ready:'+self.control.get('reason', 'unknown'))
        result = self.call(self.arm, AuthorizeMotion.Request(mode=control_mode, authority_epoch=epoch), ticket)
        if not result.success:
            raise RuntimeError('authorize_failed:'+result.message)
        state = 'ARMED_FOLLOW' if control_mode == 'FOLLOW' else 'ARMED_MANUAL'
        self.until(lambda: self.fresh_control() and self.control.get('authority_epoch') == epoch
                   and self.control.get('authority_state') == state,
                   ticket, 2., 'authorization_not_observed')
        return epoch

    def clean(self, ticket, *, stop=False):
        self.activate('IDLE', '', ticket, stop=stop)

    def selected_map(self):
        try:
            return last_pose.map_key(*last_pose.current_map())
        except (OSError, ValueError, KeyError, TypeError):
            return None

    def navigation_loaded(self):
        """True when the running navigation module can take a new position without a restart."""
        return (self.module_name == 'NAVIGATION' and not self.mapping and self.guard_profile == 'lidar'
                and self.loaded_map is not None and self.loaded_map == self.selected_map()
                and self.module.active())

    def activate(self, mode, target_id, ticket, *, stop=False, prepare=None, restart=False):
        validate_mode(mode, target_id)
        started = time.monotonic()
        warm = (prepare == 'relocalization' and not restart and self.navigation_loaded()
                and not self.lio_lost())
        load = warm or prepare == 'preload'
        switch = plan(self.module_name, mode, stop=stop, current_guard=self.guard_profile,
                      restart_navigation=bool(prepare) and not load, new_map=prepare == 'mapping',
                      load_navigation=load)
        epoch = None
        preserve_estop = False
        for step in switch.steps:
            action, _, argument = step.partition(':')
            # Complete the disarmed guard replacement before honoring a queued STOP/ESTOP.
            # The operation lock keeps all other transitions out during the discovery gap.
            if action != 'start_guard':
                self.check(ticket)
            if action == 'zero_and_stop':
                self.zero_and_stop(ticket)
                self.mode, self.phase = mode, 'STOPPING' if mode == 'IDLE' else 'STARTING'
                if prepare == 'preload':
                    self.phase = 'IDLE'  # any request may interrupt it
                elif prepare:
                    self.phase, self.detail = ('MAPPING' if prepare == 'mapping' else 'RELOCALIZING'), ''
                    self.until(self.stationary_disarmed, ticket, 5., 'stationary_disarmed_required')
            elif action == 'stop_module':
                self.stop_module(ticket)
            elif action == 'stop_guard':
                control = self.control
                if not self.fresh_control() or control.get('authority_state') not in ('DISARMED', 'ESTOP'):
                    raise RuntimeError('guard_fault_requires_explicit_reset')
                preserve_estop = control['authority_state'] == 'ESTOP'
                if preserve_estop and control.get('authority_reason') == 'estop_persistence_error':
                    raise RuntimeError('guard_estop_latch_not_persisted')
                self.guard.stop()
                self.guard_profile = None
            elif action == 'start_guard':
                self.start_guard(argument, None)
                if preserve_estop and self.control.get('authority_state') != 'ESTOP':
                    with self.gate:
                        self.guard_failed = True
                        self.mode, self.phase = 'IDLE', 'ERROR'
                        self.detail = 'estop_latch_missing_after_guard_switch'
                    raise RuntimeError(self.detail)
            elif action == 'start_module':
                self.capture_state, self.capture_at = {}, 0.
                self.map_at = self.cloud_at = -math.inf
                self.lio_fault = ''
                self.loaded_map = self.selected_map() if argument == 'NAVIGATION' else None
                self.module.start('MAPPING' if prepare == 'mapping' else argument)
                self.module_started = time.monotonic()
                self.mapping = argument == 'NAVIGATION' and (prepare == 'mapping' or not os.getenv('NAV_MAP'))
                self.module_name = argument
                self.wait_for_module(argument, ticket)
            elif action == 'claim_owner':
                self.claim_owner(target_id, ticket)
            elif action == 'arm':
                if self.module_name and not self.module.active():
                    raise RuntimeError('module_exited')
                if mode == 'NAVIGATION' and self.count_publishers(NAV_REQUEST) != 1:
                    raise RuntimeError('navigation_velocity_adapter_missing_or_conflict')
                epoch = self.authorize(argument, ticket)
        before = self.wheel_motion
        if prepare == 'relocalization':
            try:
                self.run_localization(ticket, before, warm=warm)
            except RuntimeError as exc:
                if not warm or str(exc) not in RESTART_HELPS:
                    raise
                self.get_logger().warning(f'{exc} on the loaded navigation module; restarting it')
                self.activate(mode, target_id, ticket, prepare=prepare, restart=True)
                return
            self.get_logger().info(f'localized on the {"loaded" if warm else "restarted"} navigation module '
                                   f'in {time.monotonic()-started:.0f} s')
        elif prepare == 'mapping':
            self.until(lambda: self.save_map.service_is_ready() and time.monotonic()-self.cloud_at < 1.
                       and time.monotonic()-self.map_at < 6., ticket, 30., 'mapping_not_ready')
        with self.gate:
            self.check(ticket)
            if prepare and prepare != 'preload':
                self.require_undisturbed(before)
                self.localization_required = prepare == 'mapping'
            self.epoch = epoch
            self.manual_since_ros = self.get_clock().now().nanoseconds*1e-9
            self.phase = 'IDLE' if mode == 'IDLE' else 'ACTIVE'
            self.detail = 'capture_only;model_not_integrated' if mode == 'FACE' else 'ready' if mode != 'IDLE' else ''

            if prepare and prepare != 'preload':
                self.detail = prepare + '_ok'

    def run_localization(self, ticket, before, warm=False):
        # A short-lived worker only publishes an initial pose. Never inherit a previous goal.
        self.check(ticket)
        # Search the map the module really loaded, not the default of robot.env.
        grid, cloud = last_pose.current_map()
        env = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', NAV_MAP=grid, NAV_CLOUD_MAP=cloud)
        ready = NAV_START_S
        if warm:  # a module still starting gets the rest of its time, a running one answers in seconds
            ready = max(15., NAV_START_S - (time.monotonic()-self.module_started))
        env['NAV_READY_TIMEOUT_S'] = f'{ready:.1f}'
        pose = [repr(float(v)) for v in self.relocalize_pose or ()]
        # The worker prints only its failure reason on stdout; its log goes to stderr.
        with subprocess.Popen([sys.executable, '-m', 'navigation_bringup.global_relocalize', str(ticket), *pose],
                              env=env, stdout=subprocess.PIPE, text=True) as child:
            try:
                # Inputs (25 s), Nav2 activation (75 s) and confirmation (12 s) fit inside.
                end = min(time.monotonic()+LOCALIZATION_WORKER_S-NAV_START_S+ready,
                          self.relocalize_started+RELOCALIZE_LIMIT_S)
                while child.poll() is None:
                    self.check(ticket)
                    self.require_undisturbed(before)
                    if time.monotonic() >= end:
                        raise RuntimeError('global_search_timeout')
                    time.sleep(.05)
                if child.returncode:
                    reason = (child.stdout.read().strip().splitlines() or [''])[-1]
                    raise RuntimeError(reason if re.fullmatch(r'[a-z0-9_]{1,64}', reason) else 'global_match_failed')
                if not self.module.active():
                    raise RuntimeError('module_exited')
            finally:
                if child.poll() is None:
                    child.kill()

    def relocalize(self, request, response):
        return self.prepare_navigation('relocalization', response)

    def new_map(self, request, response):
        return self.prepare_navigation('mapping', response)

    def prepare_navigation(self, kind, response):
        try:
            ticket = self.begin_preparation(kind)
        except Exception as exc:
            response.message = str(exc)
            self.get_logger().warning(f'{kind} refused: {exc}')
            return response
        return self.finish_preparation(kind, ticket, response)

    def begin_preparation(self, kind, remembered=None):
        with self.gate:
            self.require_operational()
            if self.preparing_map or self.phase not in ('ACTIVE', 'IDLE') or self.stop_pending:
                raise RuntimeError('runtime_busy')
            if self.fresh_control() and self.control.get('authority_state') in ('FAULT', 'ESTOP'):
                raise RuntimeError('guard_reset_required')
            modules, modes = (None, 'NAVIGATION'), ('IDLE', 'NAVIGATION', 'ROS_CONTROL')
            if kind == 'relocalization':  # after following: stop, unload the camera, then localize
                modules, modes = (*modules, 'PERCEPTION'), (*modes, 'FOLLOW', 'PERCEPTION')
            if self.module_name not in modules or self.mode not in modes:
                raise RuntimeError('not_in_navigation')
            if self.mapping and kind == 'mapping':
                raise RuntimeError('already_mapping')
            if kind == 'relocalization' and not self.saved_map():
                raise RuntimeError('saved_map_required')
            pose = self.current_pose()
            if kind == 'relocalization' and pose is None and self.count_publishers(OPERATOR_POSE_TOPIC):
                # Someone asserts a pose that never arrived: do not search elsewhere instead.
                raise RuntimeError('operator_pose_not_received')
            self.held_pose = None
            # A pose the operator just gave always wins over the remembered one.
            self.relocalize_pose = (pose[1:4] if pose else remembered) if kind == 'relocalization' else None
            self.pose_source = 'operator' if pose else 'last' if self.relocalize_pose else 'search'
            ticket = self.ticket(kind)
            self.preparing_map = self.localization_required = True
            self.localization_error = ''
            return ticket

    def finish_preparation(self, kind, ticket, response):
        started = self.relocalize_started = time.monotonic()
        source = self.pose_source
        if self.relocalize_pose:
            source += ' pose x=%.3f y=%.3f yaw=%.3f' % tuple(self.relocalize_pose)
        self.get_logger().info(f'{kind} started, ticket {ticket}' + (f', {source}' if kind == 'relocalization' else ''))
        try:
            self.transition('IDLE', ticket=ticket, prepare=kind)
            response.success, response.message = True, kind+'_ok'
            self.get_logger().info(f'{kind} finished in {time.monotonic()-started:.0f} s')
        except Exception as exc:
            reason = str(exc)
            if reason == 'cancelled':
                reason = 'cancelled_by_' + ('shutdown' if self.closing else self.cancel_reasons.get(ticket, 'unknown'))
            response.message = self.localization_error = reason
            if source.startswith('last') and reason == 'registration_not_confirmed':
                last_pose.discard(last_pose.default_path())  # it moved meanwhile: ask for a position
            self.get_logger().error(f'{kind} failed after {time.monotonic()-started:.0f} s: {reason}')
        finally:
            with self.gate:
                self.preparing_map = False
        return response

    def transition(self, mode, target_id='', *, stop=False, ticket=None, prepare=None):
        validate_mode(mode, target_id)
        if ticket is None:
            with self.gate:
                self.require_operational()
                if mode != 'IDLE' and self.preparing_map:
                    raise RuntimeError('relocalization_in_progress')
                if mode == 'NAVIGATION' and (self.localization_required or self.mapping):
                    raise RuntimeError('relocalization_required')
                ticket = self.ticket('stop_request' if stop else 'mode_'+mode.lower())
        if not self.operation.acquire(timeout=45.):
            raise RuntimeError('previous_operation_still_stopping')
        try:
            self.check(ticket)
            self.activate(mode, target_id, ticket, stop=stop, prepare=prepare)
        except Exception as exc:
            self.fail_cleanup(ticket)
            if ticket == self.sequence and not self.guard_failed:
                self.detail = (prepare+'_failed:' if prepare else '') + str(exc)
            raise
        finally:
            self.operation.release()

    def fail_cleanup(self, ticket):
        # A superseded transition leaves cleanup to the holder of the new ticket.
        if self.closing or self.guard_failed or ticket != self.sequence:
            return
        try:
            self.clean(ticket, stop=True)
        except Exception:
            if ticket != self.sequence:
                return
            if not self.guard_profile or not self.guard.active() or not self.guard_publishers(1):
                self.guard_failed = True
            self.mode, self.phase, self.epoch = 'IDLE', 'ERROR', None
            if self.guard_failed:
                self.detail = 'guard_lost_or_conflict'

    def localize_from_last_pose(self):
        """First NAVIGATION request without a position: localize, stay disarmed, ask again afterwards."""
        found = self.read_last_pose()
        if found is None:
            raise RuntimeError('relocalization_required')
        self.start_from(found[0])
        raise RuntimeError('relocalizing_from_last_pose')

    def start_from(self, pose):
        ticket = self.begin_preparation('relocalization', remembered=pose)
        threading.Thread(target=self.finish_preparation, daemon=True,
                         args=('relocalization', ticket, Trigger.Response())).start()

    def recover_localization(self):
        """Lost Point-LIO: localize again by itself, never authorize. A failure is left to the operator."""
        with self.gate:
            now = time.monotonic()
            if (not self.lio_lost() or self.localization_required or self.mapping or self.preparing_map
                    or self.stop_pending or self.mode not in ('IDLE', 'NAVIGATION')  # not while driven by hand
                    or self.phase not in ('ACTIVE', 'IDLE') or self.last_pose is None
                    or not self.fresh_control() or self.control.get('authority_state') in ('FAULT', 'ESTOP')
                    or self.stationary_since is None or now-self.stationary_since < LIO_STILL_S
                    or now-self.wheel_at > .3 or not self.recoveries_left()):
                return
            fault = self.lio_fault
            try:
                self.start_from(self.last_pose[0])
            except RuntimeError as exc:
                self.get_logger().warning(f'{fault}: automatic relocalization refused: {exc}')
                return
            self.lio_recoveries.append(now)
            self.get_logger().warning(f'{fault}: relocalizing by itself, run {len(self.lio_recoveries)}')

    def set_mode(self, request, response):
        try:
            if (request.mode == 'NAVIGATION' and self.localization_required and self.saved_map()
                    and not self.mapping and not self.preparing_map):
                self.localize_from_last_pose()
            self.transition(request.mode, request.target_id)
            response.success, response.detail = True, self.detail or 'stopped'
        except Exception as exc:
            response.detail = str(exc)
            if response.detail == 'relocalization_required' and self.phase == 'IDLE':
                self.detail = response.detail  # spoken and shown: otherwise the button seems dead
        response.mode = self.mode
        return response

    def follow_start(self, request, response):
        try:
            self.transition('FOLLOW')
            response.success, response.message = True, 'following'
        except Exception as exc:
            response.message = str(exc)
        return response

    def stop(self, request, response):
        try:
            self.transition('IDLE', stop=True)
            response.success, response.message = True, 'stopped'
        except Exception as exc:
            response.message = str(exc)
        return response

    def on_voice(self, message):
        if message.action.upper() in ('STOP', 'DISARM', 'ESTOP', 'EXIT'):
            stamp = message.stamp.sec+message.stamp.nanosec*1e-9
            if 0 <= self.get_clock().now().nanoseconds*1e-9-stamp <= 1.:
                self.request_stop('voice_stop')

    def request_stop(self, reason, *, unload=False):
        with self.gate:
            if (self.stop_pending or self.estop_pending or self.guard_failed or
                    self.phase in ('BOOTING', 'ERROR') or self.phase == 'IDLE' and not unload):
                return
            self.stop_pending = True
            ticket = self.ticket(reason)
        def finish():
            try:
                self.transition('IDLE', stop=not unload, ticket=ticket)
                if ticket == self.sequence:
                    self.detail = reason
            except Exception as exc:
                if ticket == self.sequence and not self.guard_failed:
                    self.detail = str(exc)
            finally:
                self.stop_pending = False
        threading.Thread(target=finish, daemon=True).start()

    def forward(self, message, mode, topic, publisher, *, conflict):
        with self.gate:
            if self.mode == mode and self.phase == 'ACTIVE':
                if self.count_publishers(topic) != 1:
                    self.request_stop(conflict)
                    return
                publisher.publish(message)  # Guard validates the original timestamp.

    def on_follow(self, message):
        self.forward(message, 'FOLLOW', '/demo/follow_request', self.follow_pub,
                     conflict='follow_publisher_conflict')

    def on_navigation(self, message):
        self.forward(message, 'NAVIGATION', NAV_REQUEST, self.external_pub,
                     conflict='navigation_publisher_conflict')

    def on_relative(self, message):
        self.forward(message, 'RELATIVE', '/demo/relative_request', self.external_pub,
                     conflict='relative_publisher_conflict')

    def on_manual(self, message):
        with self.gate:
            if (self.mode == 'ROS_CONTROL' and self.phase == 'ACTIVE' and
                    self.control.get('authority_state') == 'ARMED_MANUAL'):
                stamp = message.header.stamp.sec+message.header.stamp.nanosec*1e-9
                if stamp < self.manual_since_ros:
                    return
                if self.count_publishers('/robot/cmd_vel') != 1:
                    self.request_stop('manual_publisher_conflict')
                    return
                self.manual, self.manual_at = message, time.monotonic()

    def zero(self):
        message = TwistStamped()
        message.header.frame_id = 'base_link'
        message.header.stamp = self.get_clock().now().to_msg()
        return message

    def tick(self):
        with self.gate:
            source = SOURCE.get(self.mode, 'none') if self.phase == 'ACTIVE' else 'none'
            if source != 'follow':
                self.follow_pub.publish(self.zero())
            if source not in ('relative', 'navigation'):
                output = self.zero()
                message = self.manual
                limits = self.control.get('external_limits')
                if (source == 'manual' and self.fresh_control() and limits and message is not None
                        and time.monotonic()-self.manual_at <= .2):
                    t = message.twist
                    age = (self.get_clock().now().nanoseconds*1e-9 -
                           (message.header.stamp.sec+message.header.stamp.nanosec*1e-9))
                    radius = self.nav_turn_radius if self.guard_profile in ('lidar', 'mapping') else .4
                    output.twist.linear.x, output.twist.angular.z = manual_command(
                        (t.linear.x, t.linear.y, t.linear.z, t.angular.x, t.angular.y, t.angular.z),
                        age, message.header.frame_id, radius=radius, **limits)
                if (source == 'manual' and self.manual_override
                        and self.guard_profile in ('lidar', 'mapping')):
                    output.header.frame_id = MANUAL_FRAME
                self.external_pub.publish(output)
            held = self.current_pose()
            self.state_pub.publish(String(data=json.dumps(dict(
                mode=self.mode, phase=self.phase, detail=self.detail, generation=self.sequence,
                module=self.module_name, guard='lidar' if self.guard_profile == 'mapping' else self.guard_profile,
                source=source, mapping=self.mapping,
                operator_pose=held[0] if held else None,
                localization_required=self.localization_required, localization_error=self.localization_error,
                last_pose=self.last_pose is not None, auto_relocalize=self.recoveries_left(),
                authority_epoch=self.epoch, recording=False))))

    def require_operational(self):
        if self.closing:
            raise RuntimeError('closing')
        if self.estop_pending:
            raise RuntimeError('estop_pending')
        if self.guard_failed or self.phase == 'BOOTING':
            raise RuntimeError(self.detail if self.guard_failed else 'booting')

    def watch(self):
        self.read_last_pose()
        # The operation owner handles expected graph gaps while starting/stopping a guard.
        if not self.guard_failed and self.guard_profile is not None and self.operation.acquire(blocking=False):
            try:
                if (not self.guard.active() or time.monotonic()-self.control_at > 1.
                        or self.count_publishers('/cmd_vel') != 1
                        or self.count_publishers('/control/state') != 1):
                    with self.gate:
                        self.guard_failed = True
                        self.ticket('guard_lost_or_conflict')
                        self.mode, self.phase, self.detail = 'IDLE', 'ERROR', 'guard_lost_or_conflict'
                    return
            finally:
                self.operation.release()
        if self.phase in ('ACTIVE', 'IDLE') and self.module_name and not self.module.active():
            self.request_stop('module_exited', unload=True)
        elif self.mode == 'NAVIGATION' and self.phase == 'ACTIVE' and self.count_publishers(NAV_REQUEST) != 1:
            self.request_stop('navigation_publisher_conflict')
        else:
            self.recover_localization()

    def estop(self, request, response):
        # The gamepad can request ESTOP even between the old and new guard services.
        with self.gate:
            if self.estop_pending:
                response.message = 'estop_pending'
                return response
            self.estop_pending = True
            ticket = self.ticket('estop')
        try:
            with self.operation:
                self.check(ticket)
                result = self.call(self.estop_control, Trigger.Request(), ticket)
                response.success, response.message = result.success, result.message
                if not self.guard_failed:
                    self.clean(ticket, stop=True)
        except Exception as exc:
            response.message = str(exc)
            with self.operation:
                if not self.guard_failed:
                    self.fail_cleanup(ticket)
        finally:
            with self.gate:
                if self.guard_failed:
                    self.mode, self.phase = 'IDLE', 'ERROR'
                self.estop_pending = False
        return response

    def capture_call(self, kind, request, response, inspection, collect=False):
        response.task_id = request.task_id
        if kind == 'face' and inspection:
            response.status, response.detail = 'unavailable', 'model_not_integrated;use_/face/capture'
            return response
        try:
            goal = request_goal(kind, request, self.catalog)
        except ValueError as exc:
            response.status, response.detail = 'invalid', str(exc)
            return response
        with self.gate:
            try:
                self.require_operational()
            except RuntimeError as exc:
                response.status, response.detail = 'unavailable', str(exc)
                return response
            ticket = self.ticket('capture_'+kind)
        if not self.operation.acquire(timeout=20.):
            response.status, response.detail = 'busy', 'previous_operation_still_stopping'
            return response
        try:
            self.capture_task_id = goal['task_id']
            self.check(ticket)
            self.activate('FACE' if collect else 'FACE_UPLOAD' if kind=='face' else kind.upper(), '', ticket)
            pending = self.capture.send_goal_async(CaptureTask.Goal(**goal))
            def accepted(done):
                handle = done.result()
                if handle.accepted and (ticket != self.sequence or self.closing):
                    handle.cancel_goal_async()
            pending.add_done_callback(accepted)
            self.capture_handle = self.wait(pending, ticket)
            if not self.capture_handle.accepted:
                raise RuntimeError('capture_rejected')
            result = self.wait(self.capture_handle.get_result_async(), ticket,
                               service_timeout(request.timeout_sec, self.catalog.defaults)).result
            self.capture_handle = None  # Terminal goal: no late cancellation RPC during cleanup.
            response.task_id = goal['task_id']
            response.capture_id = result.capture_id
            response.status, response.detail = result.status, result.detail
            response.success = result.status == ('captured' if collect else 'analyzed' if inspection else 'uploaded')
            if collect:
                response.image = result.original_image
                response.detail = 'capture_only;model_not_integrated'+(';' + result.detail if result.detail and result.detail != 'model_not_integrated' else '')
            elif inspection:
                response.result_json, response.annotated_image = result.result_json, result.annotated_image
            else:
                response.upload_json = result.upload_json
                response.detail = 'capture_only;model_not_integrated'+(';' + result.detail if result.detail and result.detail != 'model_not_integrated' else '')
            # Report cleanup failure instead of an apparently successful inspection.
            self.clean(ticket)
        except Exception as exc:
            response.success = False
            if collect:
                response.image = type(response.image)()
            elif inspection:
                response.annotated_image = type(response.annotated_image)()
                response.result_json = ''
            response.status = 'cancelled' if str(exc)=='cancelled' else 'timeout' if str(exc)=='interface_timeout' else 'failed'
            response.detail = str(exc)
            if kind == 'face':
                response.detail = 'model_not_integrated;'+response.detail
            self.drain_capture()
            self.fail_cleanup(ticket)
            if ticket == self.sequence and not self.guard_failed:
                self.detail = response.detail
        finally:
            self.capture_handle = None
            self.capture_cancel_future = None
            self.capture_task_id = ''
            self.operation.release()
        return response

    def drain_capture(self):
        self.cancel_owned()
        if self.capture_handle is not None and self.capture_handle.accepted:
            done = self.capture_handle.get_result_async()
            end = time.monotonic()+2.
            while not done.done() and rclpy.ok(context=self.context) and time.monotonic() < end:
                time.sleep(.02)

    def cancel_capture(self, request, response):
        with self.gate:
            if not self.capture_task_id:
                response.detail = 'not_active'
            elif request.task_id != self.capture_task_id:
                response.detail = 'not_owner'
            else:
                self.request_stop('capture_cancelled')
                response.success, response.detail = True, 'cancel_requested'
        return response

    def collect_face(self, request, response):
        return self.capture_call('face', request, response, False, collect=True)

    def face(self, request, response):
        return self.capture_call('face', request, response, False)

    def inspect(self, kind, request, response):
        return self.capture_call(kind, request, response, True)

    def guard_publishers(self, count):
        return (self.count_publishers('/cmd_vel') == count and
                self.count_publishers('/control/state') == count)

    def start_guard(self, profile, ticket):
        self.check(ticket)
        self.until(lambda: self.guard_publishers(0), ticket, 8., 'old_guard_publishers_present')
        self.control, self.control_at = {}, 0.
        self.guard.start(profile)
        self.until(lambda: self.guard_publishers(1) and self.stop_control.service_is_ready()
                   and time.monotonic()-self.control_at < .5,
                   ticket, 30., 'guard_unavailable')
        self.guard_profile = profile
        # The camera launch starts in unarmed FOLLOW when target recovery is enabled.
        # Normalize the replacement to IDLE before starting or authorizing a module.
        self.zero_and_stop(ticket)

    def boot(self):
        ticket = self.sequence
        with self.operation:
            try:
                self.module.stop()
                self.guard.stop()
                self.start_guard('camera', None)
                self.check(ticket)
                self.clean(ticket)
            except Exception as exc:
                if ticket == self.sequence:
                    self.guard_failed = True
                    self.phase, self.detail = 'ERROR', str(exc)
                return
        self.preload(ticket)

    def preload(self, boot_ticket):
        """Load navigation while idle and disarmed, so that a position is confirmed in seconds."""
        with self.gate:
            if (not self.preload_navigation or not self.saved_map() or self.closing
                    or boot_ticket != self.sequence or self.module_name):
                return  # somebody already asked for something else
            ticket = self.ticket('preload')
        try:
            self.transition('IDLE', ticket=ticket, prepare='preload')
            self.get_logger().info('navigation preloaded, disarmed and without a position')
        except Exception as exc:
            self.get_logger().warning(f'navigation preload ended: {exc}')

    def close(self):
        self.closing = True
        self.ticket('shutdown')
        # systemd BindsTo provides the final cgroup cleanup even after process failure.
        with self.operation:
            try:
                self.module.stop()
            finally:
                self.guard.stop()


def main(args=None):
    rclpy.init(args=args)
    node = RuntimeManager()
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        executor.shutdown(timeout_sec=5.)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
