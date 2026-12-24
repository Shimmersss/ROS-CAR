"""Only this node publishes final velocity. Faults require explicit re-arming.

Follow-only options for an unattended follow entry (all default off):
- command_mode:=FOLLOW selects FOLLOW at startup (a persisted ESTOP still keeps it IDLE).
- auto_arm arms from DISARMED in FOLLOW once every check passes, like the Route A follower.
  STOP returns to IDLE, so a stop is never undone by auto_arm.
- target_grace_s (<= 1 s): a briefly invalid or late target keeps the vehicle armed while the last
  command decays to zero; a longer gap is a FAULT. Zero output when radar_required.
- target_auto_recover: a FAULT caused only by the target re-arms once every check passes again.
ESTOP, emergency-channel and every other fault stay latched and need the explicit reset.
- auto_resume: late or missing input data (safety.DATA_STOPS) holds zero and keeps the authorization;
  motion continues once every check passes again. ESTOP, STOP, a zero-stamped request (its source
  reports a fault), a second /cmd_vel publisher and configuration errors are unchanged.
- resume_on_clear (EXTERNAL with the lidar only): an obstacle in the stopping envelope holds zero
  under the same authorization and motion resumes on the next valid clear check, instead of
  latching FAULT. Stale scans, feedback, requests and every other failure still latch.
- manual_override (EXTERNAL with the lidar only): a request whose frame_id is MANUAL_FRAME is the
  operator's gamepad, forwarded by the demo runtime. It skips every scan check (publisher, age,
  clearance) so the operator keeps full control beside obstacles. Authorization, ESTOP, task
  hold, request age, speed limits, the publisher checks and the chassis watchdog still apply.
- path_clearance (needs directional_clearance): check the body swept along the arcs the vehicle can
  really follow until it stops (this request, wheel feedback, commands the driver may still hold)
  instead of a box for the maximum speed and steering. Needs directional_rear_axle_x_m, the pivot.
"""
from collections import deque
import json
import math
import os
from pathlib import Path
import time
import threading
from dataclasses import fields, replace
import signal
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.clock import Clock, ClockType
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos_event import SubscriptionEventCallbacks
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Bool
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException
from person_interfaces.msg import TargetState, FallAlarm
from roscar_interfaces.srv import SetControlMode, AuthorizeMotion
from execution_mode_interfaces.srv import TaskHold
from astra_body_adapter.follow_control import observation_is_fresh
from astra_body_adapter.fall_pause import FallPause
from .safety import SOFT_STOPS, data_pause, obstacle_pause, STATIONARY_LINEAR_MPS, STATIONARY_YAW_RPS, SafetyConfig, clearance
from .safety import DRIVER_HOLD_S, PathMotion
from .authority import MotionAuthority, AuthorityError
from .task_hold import StationaryLease

TARGET_REASONS = ('target_timeout', 'target_timestamp', 'target_invalid')


def seconds(stamp):
    return stamp.sec+stamp.nanosec*1e-9


# Frame id the demo runtime puts on forwarded gamepad commands (see manual_override).
MANUAL_FRAME = 'base_link_manual'


class MotionGuard(Node):
    def __init__(self, **kwargs):
        super().__init__('motion_guard', **kwargs)
        defaults = dict(command_mode='IDLE', motion_enabled=False, geometry_confirmed=False, stopping_model_confirmed=False, mount_calibrated=False,
                        base_frame='base_link', scan_frame='laser', expected_source='astra',
                        target_frame='astra_depth_optical_frame', request_topic='/control/cmd_vel_request',
                        scan_topic='/scan', target_topic='/perception/target_state',
                        directional_clearance=False, directional_min_turn_radius_m=0., directional_rear_axle_x_m=0.,
                        radar_required=False, ignore_near_returns=False, ignore_scan_age=False,
                        ignore_scan_timeout=False, resume_on_clear=False, mapping_zero_handoff=False,
                        manual_override=False, path_clearance=False,
                        auto_resume=False, auto_arm=False, target_grace_s=0., target_auto_recover=False,
                        pause_on_fall=False, fall_resume_s=3., fall_alarm_timeout_s=.5,
                        emergency_kws_required=True,
                        external_max_linear_mps=0., external_max_reverse_mps=0.,
                        emergency_health_timeout_s=0.5, allow_legacy_arm=False, estop_latch_path=str(Path(
                            os.environ.get('XDG_STATE_HOME', str(Path.home() / '.local/state'))) / 'roscar/estop.json'))
        defaults.update(vars(SafetyConfig()))
        for key, value in defaults.items():
            self.declare_parameter(key, value, ParameterDescriptor(read_only=True))
        self.cfg = {key:self.get_parameter(key).value for key in defaults}
        if self.cfg['ignore_scan_timeout'] and (
                not self.cfg['radar_required'] or not self.cfg['ignore_near_returns']):
            raise ValueError('Ignoring scan gaps requires the lidar mapping trial without near-return checks')
        if self.cfg['resume_on_clear'] and not self.cfg['radar_required']:
            raise ValueError('resume_on_clear requires the lidar guard')
        if self.cfg['manual_override'] and (not self.cfg['radar_required']
                                            or self.cfg['base_frame'] != 'base_link'):
            raise ValueError('manual_override requires the lidar guard on base_link')
        self.safety = SafetyConfig(**{f.name:self.cfg[f.name] for f in fields(SafetyConfig)})
        external_linear = self.cfg['external_max_linear_mps']
        external_reverse = self.cfg['external_max_reverse_mps']
        self.external_safety = replace(
            self.safety, max_linear_mps=external_linear or self.safety.max_linear_mps,
            max_reverse_mps=external_reverse or self.safety.max_reverse_mps)
        radius, axle = self.cfg['directional_min_turn_radius_m'], self.cfg['directional_rear_axle_x_m']
        if not math.isfinite(radius) or radius < 0.:
            raise ValueError('directional_min_turn_radius_m must be finite and nonnegative')
        if not math.isfinite(axle) or (radius > 0. and abs(axle) >= self.safety.length_m/2):
            raise ValueError('directional_rear_axle_x_m must locate the measured rear axle inside the body')
        if self.cfg['path_clearance'] and (not self.cfg['directional_clearance'] or not math.isfinite(axle)
                                           or not 0. < abs(axle) < self.safety.length_m/2):
            raise ValueError('path_clearance requires directional_clearance and the measured rear axle')
        self.emitted = deque(maxlen=64)  # (monotonic time, v, w) of nonzero final commands
        self.directional_geometry = dict(min_turn_radius_m=radius, rear_axle_x_m=axle)
        if self.cfg['expected_source'] not in ('astra','yolo','red_object'):
            raise ValueError('Select a real supported target source')
        if not all(self.cfg[k] for k in ('base_frame','scan_frame','target_frame')):
            raise ValueError('Explicit nonempty frames required')
        if self.cfg['base_frame'] == self.cfg['scan_frame']:
            raise ValueError('Use distinct laser/base frames and a calibrated mount')
        if self.cfg['request_topic'] in ('/chassis/cmd_vel', '/cmd_vel'):
            raise ValueError('Follow request topic must be distinct from external and output topics')
        grace = self.cfg['target_grace_s']
        if isinstance(grace, bool) or not isinstance(grace, (int, float)) or not 0 <= grace <= 1.:
            raise ValueError('target_grace_s must be within [0, 1] seconds')
        if self.cfg['command_mode'] not in ('IDLE', 'FOLLOW'):
            raise ValueError('Startup command_mode must be IDLE or FOLLOW')
        follow_only = ('auto_arm', 'target_auto_recover')
        if any(self.cfg[k] for k in follow_only) and (self.cfg['command_mode'] != 'FOLLOW' or not self.cfg['motion_enabled']):
            raise ValueError('auto_arm/target_auto_recover require command_mode=FOLLOW and motion_enabled')
        if not math.isfinite(self.cfg['emergency_health_timeout_s']) or not 0.1 <= self.cfg['emergency_health_timeout_s'] <= 0.5:
            raise ValueError('Emergency health timeout must be 0.1..0.5 seconds')
        self.authority = MotionAuthority(self.cfg['estop_latch_path'])
        if self.cfg['command_mode'] == 'FOLLOW':
            try:
                self.authority.select_mode('FOLLOW')
            except AuthorityError as exc:  # persisted ESTOP: stay IDLE until an explicit reset
                self.get_logger().warning('Startup FOLLOW not selected: '+str(exc))
        self.last_ok_at = -math.inf  # last tick that was armed and ready (monotonic)
        self.last_cmd = (0., 0.)
        self._emergency_ok = False
        self._emergency_at = -math.inf
        self.mode_since = self.get_clock().now().nanoseconds*1e-9
        self.reason = 'not_armed'
        self.last_fault = ''
        self.task_hold = StationaryLease()
        self.request = self.scan = self.target = None
        self.wheel_odom = None
        self.wheel_odom_at = -math.inf
        self.last_direction_at = {}
        self.request_lock = threading.RLock()
        # Velocity input runs concurrently with graph/TF checks. Serialize its
        # emergency zero with authority changes and the final output commit.
        self.request_group = MutuallyExclusiveCallbackGroup()
        self.received = {}
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer,self)
        self.pub = self.create_publisher(Twist,'/cmd_vel',1)
        self.fall_pause = FallPause(self.cfg['fall_resume_s'], self.cfg['fall_alarm_timeout_s'])
        if self.cfg['pause_on_fall']:
            self.create_subscription(FallAlarm, '/perception/fall_alarm', self.on_fall, 10)
        self.status_pub = self.create_publisher(String,'/control/state',10)
        self.create_subscription(TwistStamped,self.cfg['request_topic'],self.on_request,1,
                                 callback_group=self.request_group)
        self.create_subscription(TwistStamped,'/chassis/cmd_vel',self.on_external,1,
                                 callback_group=self.request_group)
        self.create_service(SetControlMode,'/control/set_mode',self.set_mode)
        self.create_subscription(LaserScan,self.cfg['scan_topic'],self.on_scan,qos_profile_sensor_data)
        if self.cfg['directional_clearance']:
            if not self.cfg['radar_required'] or self.cfg['base_frame'] != 'base_link':
                raise ValueError('Directional clearance requires the lidar guard in base_link')
            self.create_subscription(Odometry,'/odom',self.on_wheel_odom,qos_profile_sensor_data)
        self.create_subscription(TargetState,self.cfg['target_topic'],self.on_target,1)
        self.create_service(Trigger,'/control/arm',self.arm)
        self.create_service(AuthorizeMotion,'/control/authorize',self.authorize)
        self.create_service(Trigger,'/control/stop',self.stop_service)
        self.create_service(Trigger,'/control/disarm',self.stop_service)
        self.create_service(TaskHold,'/control/task_hold',self.on_task_hold)
        self.create_service(Trigger,'/control/estop',self.estop_service)
        self.create_service(Trigger,'/control/reset_estop',self.reset_estop)
        self.create_service(Trigger,'/control/reset_fault',self.reset_fault)
        self.create_service(Trigger,'/control/recover_scan_fault',self.recover_scan_fault)
        self.create_subscription(Bool,'/control/emergency_stop',self.on_estop,10)
        self.create_subscription(Bool,'/voice/emergency_healthy',self.on_emergency_health,10)
        # Watchdogs keep running if /clock pauses.
        self.timer = self.create_timer(.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def create_subscription(self, *args, **kwargs):
        # rclpy's default incompatible-QoS handler adds a waitable per subscription. Under
        # Humble Fast DDS, while a subscription's message waits for a free worker, that
        # waitable keeps waking the executor with nothing ready. The busy spin starves the
        # GIL, so a 270 ms check stalls request intake and the unchanged watchdog latches a
        # false request_timeout. The guard (and its TF listener) need no QoS event handlers:
        # an incompatible publisher still delivers nothing and the input timeouts still stop.
        kwargs.setdefault('event_callbacks', SubscriptionEventCallbacks(use_default_callbacks=False))
        return super().create_subscription(*args, **kwargs)

    @property
    def command_mode(self):
        return self.authority.command_mode

    @property
    def mode(self):
        if self.authority.armed:
            return 'ARMED'  # retained /control/state compatibility field
        if self.authority.state == 'DISARMED':
            return 'STANDBY' if self.cfg['motion_enabled'] else 'PERCEPTION_ONLY'
        return self.authority.state

    def clear_requests(self):
        with self.request_lock:
            self.request = None
            self.received.pop('request', None)
            self.mode_since = self.get_clock().now().nanoseconds * 1e-9

    def set_mode(self, request, response):
        self.publish(0., 0.)
        if self.task_hold.active(time.monotonic()) and request.mode != 'IDLE':
            response.success, response.message = False, 'Execution mode holds the vehicle stationary'
            return response
        try:
            with self.request_lock:
                self.authority.select_mode(request.mode)
                self.clear_requests()
            response.success, response.message = True, 'Disarmed; fresh zero request and explicit arm required'
            response.authority_epoch = self.authority.epoch
        except AuthorityError as exc:
            if self.authority.armed:
                self.authority.stop()
                self.clear_requests()
            response.success, response.message = False, str(exc)
        return response

    def emergency_healthy(self):
        return (not self.cfg['emergency_kws_required'] or
                (self._emergency_ok and time.monotonic() - self._emergency_at <=
                 self.cfg['emergency_health_timeout_s']))

    def on_emergency_health(self, message):
        self._emergency_ok = bool(message.data)
        self._emergency_at = time.monotonic()
        if not self._emergency_ok and self.latch_fault('emergency_channel_unhealthy'):
            self.publish(0., 0.)

    def latch_fault(self, reason):
        # A recoverable target fault must not hide a later non-target failure.
        # Preserve an existing non-target latch (and ESTOP) until explicit reset.
        with self.request_lock:
            if (self.authority.armed or (self.authority.state == 'FAULT'
                    and self.authority.reason in TARGET_REASONS and reason not in TARGET_REASONS)):
                self.authority.fault(reason)
                self.last_fault = reason
                return True
            return False

    def on_estop(self, message):
        if message.data:
            self.estop_service(None, Trigger.Response())

    def estop_service(self, request, response):
        del request
        self.publish(0., 0.)
        try:
            with self.request_lock:
                self.authority.estop()
            response.success, response.message = True, 'ESTOP latched; explicit reset then re-arm required'
        except AuthorityError as exc:
            response.success, response.message = False, str(exc)
        self.clear_requests()
        return response

    def reset_estop(self, request, response):
        del request
        self.publish(0., 0.)
        try:
            self.authority.reset_estop(self.emergency_healthy())
            self.clear_requests()
            response.success, response.message = True, 'ESTOP cleared; DISARMED, select mode and re-arm'
        except AuthorityError as exc:
            response.success, response.message = False, str(exc)
        return response

    def reset_fault(self, request, response):
        del request
        self.publish(0., 0.)
        try:
            ready = self.emergency_healthy() if self.command_mode == 'IDLE' else self.check()[0]
            with self.request_lock:
                self.authority.reset_fault(ready)
                self.clear_requests()
            response.success, response.message = True, 'FAULT cleared; DISARMED'
        except (AuthorityError, ValueError) as exc:
            response.success, response.message = False, str(exc)
        return response

    def recover_scan_fault(self, request, response):
        del request
        now = time.monotonic()
        if (self.authority.state != 'FAULT' or self.command_mode != 'IDLE'
                or self.authority.reason not in ('scan_timeout', 'scan_timestamp')
                or not self.cfg['radar_required'] or not self.emergency_healthy()
                or self.task_hold.active(now)):
            response.message = 'Guard is not stopped in a recoverable scan fault'
            return response
        scan = self.scan
        reason = self.input_problem('scan', scan, self.received, self.safety.scan_timeout_s,
                                    now, self.get_clock().now().nanoseconds*1e-9)
        if reason:
            response.message = reason
            return response
        if scan.header.frame_id != self.cfg['scan_frame'] or self.count_publishers(self.cfg['scan_topic']) != 1:
            response.message = 'Scan frame or publisher unavailable'
            return response
        self.publish(0., 0.)
        self.authority.reset_fault(True)
        self.clear_requests()
        response.success, response.message = True, 'Scan recovered; DISARMED'
        return response

    def input_problem(self, key, msg, received, timeout, now, now_ros, *, ignore_gap=False):
        if msg is None or (not ignore_gap and now-received.get(key, -math.inf) > timeout):
            return key+'_timeout'
        stamp = seconds(msg.header.stamp)
        age = now_ros - stamp
        check_age = key != 'scan' or not self.cfg['ignore_scan_age']
        if stamp <= 0 or age < 0 or (check_age and age > timeout):
            return key+'_timestamp'
        return None

    def accept_request(self, msg, source):
        with self.request_lock:
            if self.authority.state == 'ESTOP' or self.command_mode != source:
                return
            stamp = seconds(msg.header.stamp)
            age = self.get_clock().now().nanoseconds * 1e-9 - stamp
            if (msg.header.stamp.nanosec >= 1_000_000_000 or stamp <= 0.
                    or stamp <= self.mode_since or not 0. <= age <= self.safety.request_timeout_s):
                # The navigation adapter deliberately sends a zero stamp on fault.
                # Never keep driving on the previous sample, even for one more tick.
                self.request = None
                self.received.pop('request', None)
                self.last_cmd, self.last_ok_at = (0., 0.), -math.inf
                if self.cfg['auto_resume'] and stamp > 0.:
                    if self.authority.armed:
                        self.publish(0., 0.)  # Late data: tick() holds zero until a good request.
                elif self.latch_fault('request_timestamp'):
                    self.reason = 'request_timestamp'
                    self.publish(0., 0.)
                return
            self.request = msg
            self.received['request'] = time.monotonic()

    def on_request(self,msg):
        self.accept_request(msg, 'FOLLOW')

    def on_external(self,msg):
        self.accept_request(msg, 'EXTERNAL')

    def on_scan(self,msg):
        self.scan=msg; self.received['scan']=time.monotonic()

    def on_wheel_odom(self, msg):
        self.wheel_odom, self.wheel_odom_at = msg, time.monotonic()

    def braking_directions(self, safety, now_ros):
        now = time.monotonic()
        msg = self.wheel_odom
        if (msg is None or self.count_publishers('/odom') != 1
                or not 0. <= now-self.wheel_odom_at <= safety.scan_timeout_s
                or seconds(msg.header.stamp) <= 0.
                or not 0. <= now_ros-seconds(msg.header.stamp) <= safety.scan_timeout_s):
            raise ValueError('wheel_feedback_stale')
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_footprint':
            raise ValueError('unexpected_wheel_feedback_frame')
        twist = msg.twist.twist
        v, side, w = twist.linear.x, twist.linear.y, twist.angular.z
        radius = self.directional_geometry['min_turn_radius_m']
        # Only the mapping profile without near-return braking can operate
        # outside the swept-envelope speed assumptions. Never clamp odometry.
        mapping = self.cfg['mapping_zero_handoff'] and self.cfg['ignore_near_returns']
        invalid = (not all(map(math.isfinite, (v, side, w))) or abs(side) > STATIONARY_LINEAR_MPS
                   or abs(v) > 1. or abs(w) > 2.
                   or (radius and abs(w) > abs(v)/radius + STATIONARY_YAW_RPS))
        outside = (not -safety.max_reverse_mps-STATIONARY_LINEAR_MPS <= v <= safety.max_linear_mps+STATIONARY_LINEAR_MPS
                   or abs(w) > safety.max_angular_rps)
        if invalid or outside:
            self.get_logger().warning(
                f'wheel feedback v={v:.4f} side={side:.4f} yaw={w:.4f} '
                f'model=[{-safety.max_reverse_mps},{safety.max_linear_mps}] yaw_max={safety.max_angular_rps} '
                f'action={"fault" if invalid or not mapping else "mapping_diagnostic"}',
                throttle_duration_sec=1.)
        if invalid or (outside and not mapping):
            raise ValueError('wheel_feedback_outside_clearance_model')
        speeds = {1:safety.max_linear_mps, -1:safety.max_reverse_mps}
        # With path_clearance the wheels decide when the old direction has ended: the driver may still
        # execute the last command for DRIVER_HOLD_S, after that only measured motion counts. Waiting
        # for the worst stop from maximum speed held every direction change for 3-5 s.
        directions = {sign for sign, stamp in self.last_direction_at.items()
                      if now-stamp <= (DRIVER_HOLD_S if self.cfg['path_clearance']
                                       else safety.reaction_s+speeds[sign]/safety.deceleration_mps2)}
        if abs(v) > STATIONARY_LINEAR_MPS:
            directions.add(1 if v>0. else -1)
        elif abs(w) > STATIONARY_YAW_RPS:
            directions.update((-1,1))  # Steering direction is ambiguous near zero linear speed.
        return directions

    def on_target(self,msg):
        self.target=msg; self.received['target']=time.monotonic()

    def check(self):
        if self.task_hold.active(time.monotonic()):
            return False, 'task_hold', 0., 0.
        if not self.emergency_healthy():
            return False, 'emergency_channel_unhealthy', 0., 0.
        if self.command_mode == 'IDLE':
            return False,'idle',0.,0.
        if self.command_mode == 'EXTERNAL' and self.cfg['base_frame'] != 'base_link':
            return False,'external_requires_base_link',0.,0.
        if not all(self.cfg[k] for k in ('geometry_confirmed','mount_calibrated','stopping_model_confirmed')):
            return False,'unconfirmed_geometry_or_mount',0.,0.
        topics = ['/cmd_vel',
                  '/chassis/cmd_vel' if self.command_mode == 'EXTERNAL' else self.cfg['request_topic']]
        if self.command_mode == 'FOLLOW':
            topics.append(self.cfg['target_topic'])
        for topic in topics:
            if self.count_publishers(topic) != 1:
                return False,'missing_or_multiple_publishers:'+topic,0.,0.
        # Snapshot the message and its receive time together, after graph checks.
        # Never validate one request and later output a different concurrently
        # received request whose values have not passed these checks.
        with self.request_lock:
            request = self.request
            received = self.received.copy()
        manual = (self.cfg['manual_override'] and self.command_mode == 'EXTERNAL'
                  and request is not None and request.header.frame_id == MANUAL_FRAME)
        radar = self.cfg['radar_required'] and not manual
        if radar and self.count_publishers(self.cfg['scan_topic']) != 1:
            return False,'missing_or_multiple_publishers:'+self.cfg['scan_topic'],0.,0.
        now_ros=self.get_clock().now().nanoseconds*1e-9
        inputs = [('request',request,self.safety.request_timeout_s)]
        if radar:
            inputs.append(('scan',self.scan,self.safety.scan_timeout_s))
        if self.command_mode == 'FOLLOW':
            inputs.append(('target',self.target,self.safety.target_timeout_s))
        for key, msg, timeout in inputs:
            ignore_gap = key == 'scan' and self.cfg['ignore_scan_timeout']
            reason = self.input_problem(key, msg, received, timeout, time.monotonic(), now_ros,
                                        ignore_gap=ignore_gap)
            if reason:
                return False,reason,0.,0.
        target=self.target
        if self.command_mode == 'FOLLOW' and (target.is_simulated or not target.position_valid or target.status!=TargetState.TRACKING
                or target.header.frame_id != self.cfg['target_frame']
                or not all(math.isfinite(x) for x in (target.position.x,target.position.y,target.position.z,
                                                     target.horizontal_distance_m,target.bearing_rad))
                or not observation_is_fresh(now_ros,seconds(target.header.stamp),
                    seconds(target.observation_stamp),target.measurement_age_s,
                    self.safety.target_timeout_s,target.source,self.cfg['expected_source'])):
            return False,'target_invalid',0.,0.
        t=request.twist
        safety = self.external_safety if self.command_mode == 'EXTERNAL' else self.safety
        values=(t.linear.x,t.linear.y,t.linear.z,t.angular.x,t.angular.y,t.angular.z)
        if ((request.header.frame_id != self.cfg['base_frame'] and not manual)
                or not all(map(math.isfinite,values))
                or any(x!=0 for x in (t.linear.y,t.linear.z,t.angular.x,t.angular.y))
                or not -safety.max_reverse_mps <= t.linear.x <= safety.max_linear_mps
                or abs(t.angular.z)>safety.max_angular_rps):
            return False,'invalid_velocity_request',0.,0.
        if manual:
            return True,'manual_override',t.linear.x,t.angular.z
        if not self.cfg['radar_required']:
            return True,'ready_without_radar',t.linear.x,t.angular.z
        if self.scan.header.frame_id != self.cfg['scan_frame']:
            return False,'unexpected_scan_frame',0.,0.
        directions = path = None
        if self.cfg['directional_clearance'] and self.command_mode == 'EXTERNAL':
            radius = self.directional_geometry['min_turn_radius_m']
            if radius and abs(t.angular.z)*radius > abs(t.linear.x)+1.e-9:
                return False,'invalid_velocity_request',0.,0.
            try:
                directions = self.braking_directions(safety, now_ros)
            except ValueError as exc:
                return False,str(exc),0.,0.
            if self.cfg['path_clearance']:
                moving = self.wheel_odom.twist.twist
                since = time.monotonic()-DRIVER_HOLD_S
                path = PathMotion.build(t.linear.x, t.angular.z, (moving.linear.x, moving.angular.z),
                                        [(a, b) for at, a, b in tuple(self.emitted) if at >= since],
                                        self.cfg['directional_rear_axle_x_m'])
        try:
            tr=self.buffer.lookup_transform(self.cfg['base_frame'],self.cfg['scan_frame'],
                                             Time.from_msg(self.scan.header.stamp)).transform
            q=tr.rotation; xyz=tr.translation
            if (not all(math.isfinite(v) for v in (q.x,q.y,q.z,q.w,xyz.x,xyz.y,xyz.z))
                    or abs(q.x)>1e-4 or abs(q.y)>1e-4
                    or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>1e-4):
                return False,'nonplanar_or_invalid_tf',0.,0.
            yaw=2*math.atan2(q.z,q.w)
            clear,reason=clearance(self.scan,(xyz.x,xyz.y,yaw),t.linear.x,t.angular.z,safety,
                                   active_directions=directions, **self.directional_geometry,
                                   mapping_zero_handoff=self.cfg['mapping_zero_handoff'],
                                   ignore_near_returns=self.cfg['ignore_near_returns'], path=path)
            return clear,reason,t.linear.x,t.angular.z
        except TransformException:
            return False,'tf_unavailable_at_scan_time',0.,0.

    def authorize(self, request, response):
        if (request.authority_epoch != self.authority.epoch or request.mode != self.command_mode):
            response.success, response.message = False, 'Stale authorization epoch/mode'
            return response
        return self._arm(response)

    def arm(self, request, response):
        del request
        if not self.cfg['allow_legacy_arm']:
            response.success, response.message = False, 'Use epoch-bound /control/authorize'
            return response
        return self._arm(response)

    def _arm(self, response):
        if self.task_hold.active(time.monotonic()):
            response.success, response.message = False, 'Execution mode holds the vehicle stationary'
            self.publish(0., 0.)
            return response
        try:
            ready, reason, v, w = self.check()
            # Arming must never launch a buffered nonzero command.
            # Both the validated snapshot and the latest queued request must
            # be zero. Commit authority under the input lock so a nonzero
            # request cannot slip into the buffer during authorization.
            with self.request_lock:
                zero = (v == 0. and w == 0. and self.request is not None
                        and self.request.twist.linear.x == 0.
                        and self.request.twist.angular.z == 0.)
                self.authority.arm(ready and zero, self.cfg['motion_enabled'])
            response.success, response.message = True, 'Explicitly armed at zero velocity'
        except (AuthorityError, ValueError) as exc:
            self.publish(0., 0.)
            response.success, response.message = False, str(exc)
        return response

    def stop_service(self, request, response):
        del request
        with self.request_lock:
            self.authority.stop()  # STOP cannot clear an ESTOP or FAULT latch.
            self.clear_requests()
        self.reason = self.authority.reason
        self.publish(0., 0.)
        response.success, response.message = True, 'Stopped and disarmed'
        return response

    def publish(self,v,w):
        msg=Twist(); msg.linear.x=float(v); msg.angular.z=float(w); self.pub.publish(msg)
        if self.cfg['directional_clearance'] and v:
            self.last_direction_at[1 if v>0. else -1] = time.monotonic()
            self.emitted.append((time.monotonic(), float(v), float(w)))

    def on_task_hold(self, request, response):
        now = time.monotonic()
        try:
            if request.operation == 'ACQUIRE':
                if self.authority.state in ('ESTOP', 'FAULT') or not self.emergency_healthy():
                    raise ValueError('Reset fault/ESTOP and restore emergency channel before entering a mode')
                response.token = self.task_hold.acquire(request.owner, request.session_id, request.lease_sec, now)
                self.stop_service(None, Trigger.Response())
            elif request.operation == 'RENEW':
                self.task_hold.renew(request.token, request.lease_sec, now)
                response.token = request.token
            elif request.operation == 'RELEASE':
                self.task_hold.release(request.token)
                self.stop_service(None, Trigger.Response())
            else:
                raise ValueError('Expected ACQUIRE, RENEW or RELEASE')
            response.success, response.detail = True, 'Vehicle remains IDLE; explicit new authorization required'
        except ValueError as exc:
            response.success, response.detail = False, str(exc)
        return response

    def on_fall(self, message):
        now = time.monotonic()
        ros_now = self.get_clock().now().nanoseconds*1e-9
        self.fall_pause.observe(message.valid, message.stage, seconds(message.header.stamp), now, ros_now)
        if self.command_mode == 'FOLLOW' and (self.fall_pause.paused or not self.fall_pause.fresh(now, ros_now)):
            # Never replay a pre-fall command through target grace.
            self.last_cmd = (0., 0.)
            self.publish(0., 0.)

    def tick(self):
        if self.task_hold.expire(time.monotonic()):
            self.stop_service(None, Trigger.Response())
        try:
            ready, reason, v, w = self.check()
        except Exception as exc:
            ready, reason, v, w = False, 'guard_exception:' + type(exc).__name__, 0., 0.
        with self.request_lock:
            # A request callback can invalidate a snapshot while check() is busy.
            if self.request is None and (ready or self.authority.reason == 'request_timestamp'):
                ready, reason, v, w = False, 'request_timestamp', 0., 0.
            self._commit_velocity(ready, reason, v, w)

    def _commit_velocity(self, ready, reason, v, w):
        now = time.monotonic()
        follow = self.command_mode == 'FOLLOW' and self.cfg['motion_enabled']
        if follow and ready and self.cfg['auto_arm'] and self.authority.state == 'DISARMED':
            self.authority.arm(True, True)
            self.reason, self.last_ok_at, self.last_cmd = 'auto_armed', -math.inf, (0., 0.)
        if (follow and ready and self.cfg['target_auto_recover'] and self.authority.state == 'FAULT'
                and self.authority.reason in TARGET_REASONS):
            # Only a target loss recovers by itself; gate on the authority's current fault, not a past one.
            # The fresh target passed every check this tick.
            self.authority.recover_follow()
            self.last_ok_at, self.last_cmd = -math.inf, (0., 0.)
            self.get_logger().info('Target valid again after '+self.last_fault+'; re-armed')
        fall_blocked = False
        if follow and self.cfg['pause_on_fall']:
            ros_now = self.get_clock().now().nanoseconds*1e-9
            self.fall_pause.update(now, ros_now, can_resume=ready)
            fall_blocked = self.fall_pause.paused or not self.fall_pause.fresh(now, ros_now)
            if fall_blocked:
                v, w = 0., 0.
                self.last_cmd = (0., 0.)
        grace = self.cfg['target_grace_s']
        in_grace = (self.authority.armed and not ready and self.command_mode == 'FOLLOW' and grace > 0
                    and reason in TARGET_REASONS and 0 <= now-self.last_ok_at <= grace)
        if in_grace:
            # Brief target gap: stay armed and decay the last command; never extend it.
            k = 0. if self.cfg['radar_required'] else max(0., 1.-(now-self.last_ok_at)/grace)
            v, w = self.last_cmd[0]*k, self.last_cmd[1]*k
            reason = 'target_grace:'+reason
        waiting = obstacle_pause(self.cfg['resume_on_clear'],
                                 self.authority.armed and self.command_mode == 'EXTERNAL', ready, reason)
        holding = not in_grace and data_pause(self.cfg['auto_resume'], self.authority.armed, ready, reason)
        if not waiting and not holding and not in_grace and not ready and reason not in SOFT_STOPS:
            self.latch_fault(reason)
        if self.authority.armed and ready:
            self.last_ok_at, self.last_cmd = now, (v, w)
        self.reason = reason
        allowed = self.authority.armed and (ready or in_grace) and self.cfg['motion_enabled'] and not fall_blocked
        self.publish(v if allowed else 0., w if allowed else 0.)
        self.status_pub.publish(String(data=json.dumps(dict(
            mode=self.mode, authority_state=self.authority.state,
            authority_epoch=self.authority.epoch, command_mode=self.command_mode,
            ready=ready, reason=reason, last_fault=self.last_fault, fall_paused=fall_blocked,
            obstacle_waiting=waiting, holding=reason if holding else '',
            motion_enabled=self.cfg['motion_enabled'], emergency_healthy=self.emergency_healthy(),
            target_recovery_pending=(follow and self.cfg['target_auto_recover']
                                     and self.authority.state == 'FAULT'
                                     and self.authority.reason in TARGET_REASONS),
            authority_reason=self.authority.reason,
            external_limits=dict(max_linear=self.external_safety.max_linear_mps,
                                 max_reverse=self.external_safety.max_reverse_mps,
                                 max_angular=self.external_safety.max_angular_rps),
            task_hold=dict(active=self.task_hold.active(time.monotonic()), owner=self.task_hold.owner,
                           session_id=self.task_hold.session_id)))))

    def destroy_node(self):
        self.timer.cancel()
        if rclpy.ok(context=self.context):
            self.publish(0.,0.)
        return super().destroy_node()


def main(args=None):
    stopping = []

    def terminate(signum, frame):
        # ros2 launch may forward a second signal after the process group received
        # the first one. Do not interrupt final zero publication or ROS cleanup.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        stopping.append(signum)
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, terminate)
    signal.signal(signal.SIGTERM, terminate)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO); node=MotionGuard()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    except RuntimeError:
        # A stop signal landing inside rclpy's take_message surfaces as RuntimeError, not
        # KeyboardInterrupt. Treat it as the requested stop; any other RuntimeError is real.
        if not stopping:
            raise
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
