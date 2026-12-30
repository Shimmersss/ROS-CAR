"""Humble Twist -> stamped request. Nav2 never owns the final cmd_vel topic.

Commands are projected onto the car-like chassis (min_turn_radius_m > 0): no rotation
in place and no curve tighter than the steering allows. Output goes to the guard's
follow request topic, or to /chassis/cmd_vel (frame base_link) for EXTERNAL goal navigation, or
to /navigation/cmd_vel_request when the navigation runtime owns /chassis/cmd_vel."""
import copy
import json
import math
import time
import signal
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import Twist,TwistStamped
from std_msgs.msg import String
from .geometry import ackermann_limit
from nav2_msgs.msg import SpeedLimit
from .speed_gears import DEFAULT_GEAR, SPEEDS, requested_gear, scale


MOVE_TTL = .2


class VelocityAdapter(Node):
    def __init__(self,**kwargs):
        super().__init__('nav_velocity_adapter',**kwargs)
        for key,value in dict(mppi_forward=0.,half_x=0.,half_y=0.,preview_decel=.114,preview_reaction_s=.35,
                              nav_gears=False,hold_on_gap=False,command_loss_s=MOVE_TTL,base_frame='base_footprint',output_topic='/control/cmd_vel_request',
                              min_turn_radius_m=0.,max_angular_rps=.5,max_reverse_mps=0.,rear_axle_x_m=0.,
                              conformal_cbf_mode='off',guard_max_angular_rps=0.,
                              guard_length_m=.34,guard_width_m=.22,guard_margin_m=.03,
                              conformal_reset_on_epoch=True,
                              conformal_cbf_samples=200,conformal_cbf_horizon=20).items():
            self.declare_parameter(key,value,ParameterDescriptor(read_only=True))
        # /navigation/cmd_vel_request: the navigation runtime forwards it to /chassis/cmd_vel
        # only in NAVIGATION mode (the gamepad shares that guard input in ROS_CONTROL).
        if self.get_parameter('output_topic').value not in ('/control/cmd_vel_request','/chassis/cmd_vel',
                                                            '/navigation/cmd_vel_request'):
            raise ValueError('output_topic must be a motion_guard request topic or the navigation runtime input')
        ackermann_limit(0.,0.,self.get_parameter('min_turn_radius_m').value,self.get_parameter('max_angular_rps').value)
        self.max_reverse_mps=self.get_parameter('max_reverse_mps').value
        if not math.isfinite(self.max_reverse_mps) or self.max_reverse_mps<0.:
            raise ValueError('max_reverse_mps must be finite and nonnegative')
        self.loss_s = self.get_parameter('command_loss_s').value
        if not MOVE_TTL <= self.loss_s <= .5:
            raise ValueError('command_loss_s must be within [0.2, 0.5]')
        # Any gap sends fresh zeros and motion continues with the next new command. Only a fault
        # reported by the navigator still invalidates the request (user 2026-12-23).
        self.hold = self.get_parameter('hold_on_gap').value
        self.gears = self.get_parameter('nav_gears').value
        self.forward = self.get_parameter('mppi_forward').value
        self.preview = None
        if self.forward:
            from .maneuver import FLOOR, Maneuver
            from .mppi import Preview
            if not (0 < self.forward <= .5 and 0 < self.max_reverse_mps <= .3
                    and all(0 < self.get_parameter(k).value <= 1. for k in ('half_x','half_y','preview_decel'))
                    and 0 < self.get_parameter('preview_reaction_s').value <= 3.
                    and abs(self.get_parameter('rear_axle_x_m').value) < self.get_parameter('half_x').value
                    and self.get_parameter('output_topic').value == '/navigation/cmd_vel_request'):
                raise ValueError('Invalid MPPI adapter configuration')
            self.preview = Preview(self)
            radius = self.get_parameter('min_turn_radius_m').value
            self.floor, self.maneuver = FLOOR, Maneuver(radius) if radius else None
            self.pace = 0.  # speed the wheels may still have, falling slower than the command
            self.solver = None
            self.sent = -math.inf
        self.conformal_bridge = None
        cbf_mode = self.get_parameter('conformal_cbf_mode').value
        if self.preview and cbf_mode != 'off':
            from .conformal_cbf_bridge import ConformalCBFBridge
            from .swept_cbf import ShieldLimits
            guard_w = self.get_parameter('guard_max_angular_rps').value or self.get_parameter('max_angular_rps').value
            limits = ShieldLimits(
                length_m=float(self.get_parameter('guard_length_m').value),
                width_m=float(self.get_parameter('guard_width_m').value),
                margin_m=float(self.get_parameter('guard_margin_m').value),
                rear_axle_x_m=float(self.get_parameter('rear_axle_x_m').value),
                reaction_s=float(self.get_parameter('preview_reaction_s').value),
                deceleration_mps2=float(self.get_parameter('preview_decel').value),
                max_linear_mps=float(self.forward),
                max_reverse_mps=float(self.max_reverse_mps),
                max_angular_rps=float(guard_w),
                min_turn_radius_m=float(self.get_parameter('min_turn_radius_m').value),
            )
            num_samples = int(self.get_parameter('conformal_cbf_samples').value)
            horizon = int(self.get_parameter('conformal_cbf_horizon').value)
            if not (40 <= num_samples <= 600 and 8 <= horizon <= 40):
                raise ValueError('conformal_cbf_samples must be in [40, 600] and conformal_cbf_horizon in [8, 40]')
            self.conformal_bridge = ConformalCBFBridge(
                self, cbf_mode, limits,
                reset_on_epoch=bool(self.get_parameter('conformal_reset_on_epoch').value),
                num_samples=num_samples,
                horizon=horizon,
            )
        if self.gears or self.preview:
            self.limit_pub = self.create_publisher(SpeedLimit, '/navigation/speed_limit', 1)
        if self.gears:
            if self.get_parameter('output_topic').value != '/navigation/cmd_vel_request':
                raise ValueError('Navigation gears require the runtime gateway')
            self.gear, self.gear_epoch, self.last_shift = DEFAULT_GEAR, None, 0
            self.last_epoch = None
            self.gear_pub = self.create_publisher(String, '/navigation/speed_gear', 1)
            self.create_subscription(String, '/navigation/gear_request', self.shift, 1)
            self.create_timer(1., self.limit_controller, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.gap_failed = False
        self.invalid_reported = False
        self.command=None;self.command_at=-float('inf');self.status=None;self.status_at=-float('inf')
        self.allowed_since=None
        self.motion_seen=False
        self.pub=self.create_publisher(TwistStamped,self.get_parameter('output_topic').value,1)
        self.create_subscription(Twist,'/navigation/cmd_vel_raw',self.on_command,1)
        self.create_subscription(String,'/navigation/state',self.on_state,1)
        self.create_timer(.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def limit_controller(self, changed=False):
        # Nav2 can reconnect after this adapter. Refresh its ceiling, never a velocity.
        now = self.get_clock().now()
        limit = SpeedLimit(percentage=False, speed_limit=SPEEDS[self.gear])
        limit.header.stamp = now.to_msg()
        if not self.preview:
            self.limit_pub.publish(limit)
        if self.gear_epoch is not None:
            self.gear_pub.publish(String(data=json.dumps(dict(
                stamp_ns=now.nanoseconds, epoch=self.gear_epoch, gear=self.gear+1,
                speed_mps=SPEEDS[self.gear], changed=changed))))

    def shift(self, msg):
        now = self.get_clock().now().nanoseconds
        status = self.status
        if (not status or status.get('fault') or self.gap_failed or self.gear_epoch is None
                or not 0 <= now-status['stamp_ns'] <= 300_000_000 or time.monotonic()-self.status_at > .3
                or self.count_publishers('/navigation/state') != 1
                or self.count_publishers('/navigation/gear_request') != 1):
            return
        try:
            request = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        gear = requested_gear(request, self.gear_epoch, now, self.last_shift, self.gear)
        if gear is None:
            return
        self.gear, self.last_shift = gear, request['stamp_ns']
        # A downshift caps the cached command too. An upshift waits for new Nav2 data.
        if self.command is not None:
            t = self.command.twist
            t.linear.x, t.angular.z = scale(t.linear.x, t.angular.z, SPEEDS[gear],
                                         self.get_parameter('max_angular_rps').value)
        self.limit_controller(changed=True)

    def cruise(self, v, w):
        cap = SPEEDS[self.gear] if self.gear_epoch is not None else SPEEDS[0]
        if v < 0:
            cap = SPEEDS[0]  # No reverse speed increase.
        else:
            dt = time.monotonic()-self.command_at
            previous = self.command.twist.linear.x if self.command and 0 <= dt <= MOVE_TTL else 0.
            # Start in low and limit acceleration, never delay a slowdown or stop.
            cap = min(cap, max(SPEEDS[0], previous + .4*min(.1, max(0., dt))))
        return scale(v, w, cap, self.get_parameter('max_angular_rps').value)

    def dynamic(self, v, w):
        now = time.monotonic()
        dt = now-self.command_at
        previous = self.command.twist.linear.x if self.command and 0 <= dt <= MOVE_TTL else 0.
        forward = self.forward
        if self.gears:
            forward = min(forward, SPEEDS[self.gear] if self.gear_epoch is not None else SPEEDS[0])
        fwd, rev, reversing = self.preview.limits(max(0., previous), forward, self.max_reverse_mps)
        # Humble scales both directions by the same ratio. The adapter always
        # clips both components independently of solver timing and gear changes.
        solver = self.forward if reversing else min(self.forward, max(.10, round(fwd, 3)))
        if solver != self.solver or now-self.sent >= .2:
            limit = SpeedLimit(percentage=False, speed_limit=solver)
            limit.header.stamp = self.get_clock().now().to_msg()
            self.limit_pub.publish(limit)
            self.solver, self.sent = solver, now
        if not fwd or not rev or self.allowed_since is None or self.gap_failed:
            if self.maneuver:
                self.maneuver.reset()
            return 0., 0.
        pose, path, end = self.preview.view
        left = (self.status or {}).get('distance_remaining')
        if type(left) not in (int, float) or not left > .5:
            end = None  # Beside the goal only the position counts, its heading is not chased.
        track = self.maneuver and self.maneuver.step(pose, path, v, now, end)
        if track:
            # The caps below still apply; scale() slows a sharp turn without widening it.
            gear, bend = track
            v = gear*max(self.floor, rev if gear < 0 else fwd)
            w = v*bend
        cap = rev if v < 0 else fwd
        if v:
            cap = min(cap, self.preview.arc_limit(v, w))
        prior = max(0., -previous if v < 0 else previous)
        cap = min(cap, max(.08 if v < 0 else .10, prior + .38*min(.1, max(0., dt))))
        turn = self.get_parameter('max_angular_rps').value
        v, w = scale(v, w, cap, turn)
        # The steering answers faster than the speed: at the old speed the full new bend would turn
        # the wheels past the guard's yaw limit. Open the bend as the car slows down.
        pace = max(abs(v), self.pace)
        self.pace = pace-.12*min(.1, max(0., dt))
        if v:
            limit = turn*abs(v)/pace
            w = max(-limit, min(limit, w))
        return v, w

    def moving(self):
        return self.command is not None and (self.command.twist.linear.x != 0. or
                                             self.command.twist.angular.z != 0.)

    def on_command(self,msg):
        # A late callback must not hide a full outage between two timer ticks.
        if (not self.hold and self.loss_s > MOVE_TTL and self.motion_seen and self.moving()
                and time.monotonic()-self.command_at >= self.loss_s):
            self.gap_failed = True
        try:
            v,w = msg.linear.x,msg.angular.z
            if not math.isfinite(v) or not math.isfinite(w):
                raise ValueError('invalid command')
            if self.conformal_bridge is not None:
                v,w = self.conformal_bridge.compute(v,w,time.monotonic())
                max_w = self.conformal_bridge.limits.max_angular_rps
                v,w = ackermann_limit(v,w,self.get_parameter('min_turn_radius_m').value,max_w)
            else:
                if self.preview:
                    v,w = self.dynamic(v,w)
                elif self.gears:
                    v,w = self.cruise(v,w)
                v,w=ackermann_limit(v,w,self.get_parameter('min_turn_radius_m').value,
                                    self.get_parameter('max_angular_rps').value)
        except ValueError:
            self.command=None;return  # Non-finite input: no command, the guard sees it expire.
        if self.max_reverse_mps and v < -self.max_reverse_mps:
            # Retain steering curvature when limiting longitudinal reverse speed.
            w *= -self.max_reverse_mps/v
            v = -self.max_reverse_mps
        m=TwistStamped();m.header.stamp=self.get_clock().now().to_msg()
        m.header.frame_id=self.get_parameter('base_frame').value
        m.twist.linear.x,m.twist.angular.z=float(v),float(w)  # Planar only; y/z/roll/pitch stay zero.
        self.command=m;self.command_at=time.monotonic()
        if self.allowed_since is not None and (v != 0. or w != 0.):
            self.motion_seen=True

    def on_state(self,msg):
        try:
            value=json.loads(msg.data)
            if (not isinstance(value,dict) or not isinstance(value.get('allow_motion'),bool)
                    or not isinstance(value.get('fault'),bool)
                    or type(value.get('stamp_ns')) is not int):
                raise ValueError('Malformed navigation state')
            stamp=int(value['stamp_ns']);age=(self.get_clock().now().nanoseconds-stamp)*1e-9
            if stamp<=0 or not 0<=age<=.3:raise ValueError('Stale navigation state')
        except (ValueError,TypeError,KeyError,OverflowError):
            self.status=None
            self.command=None
            self.allowed_since=None
            self.motion_seen=False
            return
        if (self.gears or self.preview or self.loss_s > MOVE_TTL) and value['allow_motion']:
            epoch = value.get('armed_epoch')
            if (value.get('task') != 'goal' or value.get('active') is not True
                    or value.get('ready') is not True or type(epoch) is not int or epoch < 0
                    or (self.allowed_since is not None and self.status is not None
                        and self.status.get('armed_epoch') != epoch)):
                if self.hold:
                    self.command = self.allowed_since = None
                    self.motion_seen = False
                else:
                    self.gap_failed = True
        if self.gears:
            epoch = value.get('armed_epoch')
            if value.get('task') != 'goal' or type(epoch) is not int or epoch < 0:
                epoch = None
            if epoch != self.gear_epoch:
                self.gear_epoch = epoch
                # A transient missing status must not upshift a low gear under the same ticket.
                if epoch is not None and self.last_epoch != epoch:
                    self.gear, self.last_epoch = DEFAULT_GEAR, epoch
                self.command = self.allowed_since = None
                self.motion_seen = False
                self.limit_controller()
        self.status=value;self.status_at=time.monotonic()
        if self.preview and (not value['allow_motion'] or self.allowed_since is None):
            self.preview.path = None  # Do not reuse a previous goal's reverse segment.
        if not value['allow_motion']:
            self.gap_failed = False
            self.command=None;self.allowed_since=None;self.motion_seen=False
        elif self.allowed_since is None:
            self.allowed_since=time.monotonic();self.command=None

    def back_off(self, status):
        """Slow move off an obstacle asked for by the goal navigator; the guard checks it like any command."""
        ask = status.get('escape')
        epoch = status.get('armed_epoch')
        if (not self.hold or not self.max_reverse_mps or status.get('active') is not True
                or status.get('ready') is not True or type(epoch) is not int or epoch < 0
                or not isinstance(ask, list) or len(ask) != 2
                or not all(type(v) in (int, float) and math.isfinite(v) for v in ask)
                or not 0 < abs(ask[0]) <= min(.08, self.max_reverse_mps)+1e-9):
            return 0., 0.
        return ackermann_limit(float(ask[0]), float(ask[1]), self.get_parameter('min_turn_radius_m').value,
                               self.get_parameter('max_angular_rps').value)

    def tick(self):
        now=time.monotonic()
        result=TwistStamped();result.header.frame_id=self.get_parameter('base_frame').value
        status=self.status
        healthy=(status is not None and now-self.status_at<=.3
                 and self.count_publishers('/navigation/state')==1)
        if not self.hold and self.loss_s > MOVE_TTL and self.allowed_since is not None:
            if (not healthy or status.get('fault', False)
                    or not 0 <= self.get_clock().now().nanoseconds-status['stamp_ns'] <= 300_000_000
                    or (self.motion_seen and self.moving() and now-self.command_at >= self.loss_s)):
                self.gap_failed = True
        if healthy and not self.gap_failed and not status.get('fault',False):
            if not status['allow_motion']:
                result.header.stamp=self.get_clock().now().to_msg()
                result.twist.linear.x,result.twist.angular.z=self.back_off(status)
            elif (self.command is not None and now-self.command_at<=MOVE_TTL
                  and self.count_publishers('/navigation/cmd_vel_raw')==1):
                result=copy.deepcopy(self.command)  # Never refresh an old command's stamp.
            elif (self.motion_seen and self.moving() and MOVE_TTL < now-self.command_at < self.loss_s
                  and self.count_publishers('/navigation/cmd_vel_raw') == 1):
                # Only a new zero may bridge a short controller gap. Never extend motion.
                result.header.stamp = self.get_clock().now().to_msg()
            elif (self.command is not None and now-self.command_at<=2.
                  and self.command.twist.linear.x==0. and self.command.twist.angular.z==0.
                  and self.count_publishers('/navigation/cmd_vel_raw')==1):
                # Nav2 ended on an explicit zero (abort or replan): keep standing still until
                # the goal navigator reports the result, instead of expiring into a FAULT.
                result.header.stamp=self.get_clock().now().to_msg()
            elif not self.motion_seen and self.allowed_since is not None and now-self.allowed_since<2.:
                result.header.stamp=self.get_clock().now().to_msg()  # Initial planning grace, zero only.
        if self.hold and not (status and status.get('fault')) and result.header.stamp.sec == 0:
            result.header.stamp = self.get_clock().now().to_msg()  # Zero speed, fresh stamp.
        # Missing/fault status or expired command -> zero with unknown stamp: guard latches FAULT.
        self.pub.publish(result)
        # Diagnose only after sending the stop. Do not flood the executor on a latched fault.
        invalid = result.header.stamp.sec == 0 and result.header.stamp.nanosec == 0
        if invalid and not self.invalid_reported:
            self.get_logger().warning(
                'invalid navigation request: status=%s healthy=%s fault=%s gap_failed=%s '
                'status_age=%.3f raw_age=%.3f motion_seen=%s raw_publishers=%d'
                % ((status or {}).get('reason', 'missing_or_invalid'), healthy,
                   (status or {}).get('fault'), self.gap_failed, now-self.status_at,
                   now-self.command_at, self.motion_seen, self.count_publishers('/navigation/cmd_vel_raw')))
        self.invalid_reported = invalid


def main(args=None):
    def terminate(signum, frame):
        # ros2 launch may forward a second signal after the process group received
        # the first one. Do not interrupt final zero publication or ROS cleanup.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, terminate)
    signal.signal(signal.SIGTERM, terminate)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO);n=VelocityAdapter()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
