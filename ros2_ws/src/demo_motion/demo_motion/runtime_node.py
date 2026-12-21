"""Resident demo facade: one heavy mode, one velocity gateway, voice stays resident."""
import json
import math
import os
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
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import PointCloud2
from rclpy.qos import qos_profile_sensor_data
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
from .runtime import GuardOwner, ModuleOwner, CAPTURE_MODES, validate_mode, manual_command
from .switching import SOURCE, plan

NAV_REQUEST = '/navigation/cmd_vel_request'
LOCALIZATION_WORKER_S = 100.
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
        self.localization_required = False
        self.stationary_since, self.wheel_at = None, -math.inf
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
                                     ('/demo/follow_request', self.on_follow, TwistStamped),
                                     ('/demo/relative_request', self.on_relative, TwistStamped),
                                     (NAV_REQUEST, self.on_navigation, TwistStamped),
                                     ('/perception/owner_state', self.on_owner, OwnerState),
                                     ('/robot/cmd_vel', self.on_manual, TwistStamped),
                                     ('/voice/command', self.on_voice, VoiceCommand)]:
            self.create_subscription(typ, topic, callback, 10, callback_group=self.group)
        self.create_subscription(Odometry, '/odom', self.on_wheel, qos_profile_sensor_data)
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

    def on_map(self, raw):
        self.map_at = time.monotonic()

    def on_cloud(self, raw):
        self.cloud_at = time.monotonic()

    def on_wheel(self, message):
        now = time.monotonic()
        v = message.twist.twist
        stamp = message.header.stamp
        age = (self.get_clock().now().nanoseconds - stamp.sec*10**9 - stamp.nanosec)*1e-9
        with self.gate:
            if not (0 <= age <= .3 and abs(v.linear.x) <= .005 and abs(v.angular.z) <= .03):
                self.stationary_since = None
            elif self.stationary_since is None or now-self.wheel_at > .3:
                self.stationary_since = now
            self.wheel_at = now

    def stationary_disarmed(self):
        now = time.monotonic()
        return (self.fresh_control() and self.control.get('authority_state') == 'DISARMED'
                and self.control.get('command_mode') == 'IDLE' and self.count_publishers('/odom') == 1
                and self.stationary_since is not None and now-self.stationary_since >= .5
                and now-self.wheel_at < .3)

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

    def ticket(self):
        with self.gate:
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

    def activate(self, mode, target_id, ticket, *, stop=False, prepare=None):
        validate_mode(mode, target_id)
        switch = plan(self.module_name, mode, stop=stop, current_guard=self.guard_profile,
                      restart_navigation=bool(prepare), new_map=prepare == 'mapping')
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
                if prepare:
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
                self.module.start('MAPPING' if prepare == 'mapping' else argument)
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
        if prepare == 'relocalization':
            self.run_localization(ticket)
        elif prepare == 'mapping':
            self.until(lambda: self.save_map.service_is_ready() and time.monotonic()-self.cloud_at < 1.
                       and time.monotonic()-self.map_at < 6., ticket, 30., 'mapping_not_ready')
        with self.gate:
            self.check(ticket)
            if prepare:
                if not self.stationary_disarmed():
                    raise RuntimeError('not_stationary')
                self.localization_required = prepare == 'mapping'
            self.epoch = epoch
            self.manual_since_ros = self.get_clock().now().nanoseconds*1e-9
            self.phase = 'IDLE' if mode == 'IDLE' else 'ACTIVE'
            self.detail = 'capture_only;model_not_integrated' if mode == 'FACE' else 'ready' if mode != 'IDLE' else ''

            if prepare:
                self.detail = prepare + '_ok'

    def run_localization(self, ticket):
        # A short-lived worker only publishes an initial pose. Never inherit a previous goal.
        self.check(ticket)
        env = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
        with subprocess.Popen([sys.executable, '-m', 'navigation_bringup.global_relocalize', str(ticket)],
                              env=env) as child:
            try:
                # Inputs (25 s), Nav2 activation (45 s) and confirmation (12 s) fit inside.
                end = time.monotonic()+LOCALIZATION_WORKER_S
                while child.poll() is None:
                    self.check(ticket)
                    if not self.stationary_disarmed():
                        raise RuntimeError('stationary_disarmed_required')
                    if time.monotonic() >= end:
                        raise RuntimeError('global_search_timeout')
                    time.sleep(.05)
                if child.returncode or not self.module.active():
                    raise RuntimeError('global_match_failed')
            finally:
                if child.poll() is None:
                    child.kill()

    def relocalize(self, request, response):
        return self.prepare_navigation('relocalization', response)

    def new_map(self, request, response):
        return self.prepare_navigation('mapping', response)

    def prepare_navigation(self, kind, response):
        with self.gate:
            try:
                self.require_operational()
                if self.preparing_map or self.phase not in ('ACTIVE', 'IDLE') or self.stop_pending:
                    raise RuntimeError('runtime_busy')
                if self.module_name not in (None, 'NAVIGATION') or self.mode not in ('IDLE', 'NAVIGATION', 'ROS_CONTROL'):
                    raise RuntimeError('not_in_navigation')
                if self.mapping and kind == 'mapping':
                    raise RuntimeError('already_mapping')
                if kind == 'relocalization' and not all(os.environ.get(k) for k in ('NAV_MAP', 'NAV_CLOUD_MAP')):
                    raise RuntimeError('saved_map_required')
                ticket = self.ticket()
                self.preparing_map = self.localization_required = True
            except Exception as exc:
                response.message = str(exc)
                return response
        try:
            self.transition('IDLE', ticket=ticket, prepare=kind)
            response.success, response.message = True, kind+'_ok'
        except Exception as exc:
            response.message = str(exc)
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
                ticket = self.ticket()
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

    def set_mode(self, request, response):
        try:
            self.transition(request.mode, request.target_id)
            response.success, response.detail = True, self.detail or 'stopped'
        except Exception as exc:
            response.detail = str(exc)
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
            ticket = self.ticket()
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
            self.state_pub.publish(String(data=json.dumps(dict(
                mode=self.mode, phase=self.phase, detail=self.detail, generation=self.sequence,
                module=self.module_name, guard='lidar' if self.guard_profile == 'mapping' else self.guard_profile,
                source=source, mapping=self.mapping,
                authority_epoch=self.epoch, recording=False))))

    def require_operational(self):
        if self.closing:
            raise RuntimeError('closing')
        if self.estop_pending:
            raise RuntimeError('estop_pending')
        if self.guard_failed or self.phase == 'BOOTING':
            raise RuntimeError(self.detail if self.guard_failed else 'booting')

    def watch(self):
        # The operation owner handles expected graph gaps while starting/stopping a guard.
        if not self.guard_failed and self.guard_profile is not None and self.operation.acquire(blocking=False):
            try:
                if (not self.guard.active() or time.monotonic()-self.control_at > 1.
                        or self.count_publishers('/cmd_vel') != 1
                        or self.count_publishers('/control/state') != 1):
                    with self.gate:
                        self.guard_failed = True
                        self.ticket()
                        self.mode, self.phase, self.detail = 'IDLE', 'ERROR', 'guard_lost_or_conflict'
                    return
            finally:
                self.operation.release()
        if self.phase in ('ACTIVE', 'IDLE') and self.module_name and not self.module.active():
            self.request_stop('module_exited', unload=True)
        elif self.mode == 'NAVIGATION' and self.phase == 'ACTIVE' and self.count_publishers(NAV_REQUEST) != 1:
            self.request_stop('navigation_publisher_conflict')

    def estop(self, request, response):
        # The gamepad can request ESTOP even between the old and new guard services.
        with self.gate:
            if self.estop_pending:
                response.message = 'estop_pending'
                return response
            self.estop_pending = True
            ticket = self.ticket()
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
            ticket = self.ticket()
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

    def close(self):
        self.closing = True
        self.ticket()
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
