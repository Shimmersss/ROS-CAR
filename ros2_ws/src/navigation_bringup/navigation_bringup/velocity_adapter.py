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


class VelocityAdapter(Node):
    def __init__(self,**kwargs):
        super().__init__('nav_velocity_adapter',**kwargs)
        for key,value in dict(base_frame='base_footprint',output_topic='/control/cmd_vel_request',
                              min_turn_radius_m=0.,max_angular_rps=.5,max_reverse_mps=0.).items():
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
        self.command=None;self.command_at=-float('inf');self.status=None;self.status_at=-float('inf')
        self.allowed_since=None
        self.motion_seen=False
        self.pub=self.create_publisher(TwistStamped,self.get_parameter('output_topic').value,1)
        self.create_subscription(Twist,'/navigation/cmd_vel_raw',self.on_command,1)
        self.create_subscription(String,'/navigation/state',self.on_state,1)
        self.create_timer(.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_command(self,msg):
        try:
            v,w=ackermann_limit(msg.linear.x,msg.angular.z,self.get_parameter('min_turn_radius_m').value,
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
        self.status=value;self.status_at=time.monotonic()
        if not value['allow_motion']:
            self.command=None;self.allowed_since=None;self.motion_seen=False
        elif self.allowed_since is None:
            self.allowed_since=time.monotonic();self.command=None

    def tick(self):
        now=time.monotonic()
        result=TwistStamped();result.header.frame_id=self.get_parameter('base_frame').value
        status=self.status
        healthy=(status is not None and now-self.status_at<=.3
                 and self.count_publishers('/navigation/state')==1)
        if healthy and not status.get('fault',False):
            if not status['allow_motion']:
                result.header.stamp=self.get_clock().now().to_msg()
            elif (self.command is not None and now-self.command_at<=.2
                  and self.count_publishers('/navigation/cmd_vel_raw')==1):
                result=copy.deepcopy(self.command)  # Never refresh an old command's stamp.
            elif not self.motion_seen and self.allowed_since is not None and now-self.allowed_since<2.:
                result.header.stamp=self.get_clock().now().to_msg()  # Initial planning grace, zero only.
        # Missing/fault status or expired command -> zero with unknown stamp: guard latches FAULT.
        self.pub.publish(result)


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
