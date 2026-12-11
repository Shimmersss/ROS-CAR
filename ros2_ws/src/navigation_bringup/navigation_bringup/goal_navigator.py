"""Guarded map-goal navigation without any camera: PoseStamped goals -> NavigateToPose.

Motion authority stays with motion_guard in EXTERNAL mode: a goal is accepted only while
the guard reports ARMED_MANUAL/EXTERNAL (explicit /control/set_mode + /control/authorize).
Stale odometry or localization, or the guard leaving that state, cancels the goal and
latches a fault (zero output; the velocity adapter then lets the guard latch FAULT too).
/navigation/cancel_goal stops and clears the navigator fault.
With runtime_state_topic set (navigation entry with the gamepad runtime), the runtime must also
report NAVIGATION/ACTIVE for that same epoch: an EXTERNAL epoch armed for gamepad driving
(ROS_CONTROL) never accepts or keeps a map goal.
"""
import json
import math
import signal
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rcl_interfaces.msg import ParameterDescriptor
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from .geometry import goal_xy_yaw
from .localization_health import LocalizationHealth


def seconds(stamp):
    return stamp.sec+stamp.nanosec*1e-9


class GoalNavigator(Node):
    def __init__(self, **kwargs):
        super().__init__('navigation_goal_navigator', **kwargs)
        defaults = dict(goal_topic='/navigation/goal_pose', odom_topic='/odom', map_frame='map',
                        odom_frame='odom', base_frame='base_footprint', odom_timeout_s=.5,
                        localization_health_timeout_s=0., runtime_state_topic='', retry_aborted_goal=False)
        for key, value in defaults.items():
            self.declare_parameter(key, value, ParameterDescriptor(read_only=True))
        self.cfg = {k: self.get_parameter(k).value for k in defaults}
        if not math.isfinite(self.cfg['odom_timeout_s']) or self.cfg['odom_timeout_s'] <= 0:
            raise ValueError('odom_timeout_s must be positive and finite')
        self.localization = LocalizationHealth(self, self.cfg['map_frame'],
                                               self.cfg['localization_health_timeout_s'])
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.pub = self.create_publisher(String, '/navigation/state', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/navigation/active_goal', 10)
        self.odom = self.guard = self.runtime = None
        self.odom_at = self.guard_at = self.runtime_at = -math.inf
        self.requested = self.current = None
        self.retries = 0
        self.retry_at = 0.
        self.goal_epoch = None
        self.goal_handle = self.pending = None
        self.canceling = False
        self.active = self.fault = False
        self.reason = 'waiting_for_goal'
        self.distance_remaining = None
        self.create_subscription(PoseStamped, self.cfg['goal_topic'], self.on_goal, 1)
        self.create_subscription(Odometry, self.cfg['odom_topic'], self.on_odom, 1)
        self.create_subscription(String, '/control/state', self.on_guard, 1)
        if self.cfg['runtime_state_topic']:
            self.create_subscription(String, self.cfg['runtime_state_topic'], self.on_runtime, 1)
        self.create_service(Trigger, '/navigation/cancel_goal', self.cancel_service)
        self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_odom(self, msg):
        self.odom, self.odom_at = msg, time.monotonic()

    def on_guard(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            data = None
        self.guard = data if isinstance(data, dict) else None
        self.guard_at = time.monotonic()

        self.check_goal_authority()

    def on_runtime(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            data = None
        self.runtime = data if isinstance(data, dict) else None
        self.runtime_at = time.monotonic()
        self.check_goal_authority()

    def runtime_allows(self, epoch):
        topic = self.cfg['runtime_state_topic']
        if not topic:
            return True
        r = self.runtime
        return (r is not None and time.monotonic()-self.runtime_at <= .3
                and r.get('mode') == 'NAVIGATION' and r.get('phase') == 'ACTIVE'
                and r.get('authority_epoch') == epoch and self.count_publishers(topic) == 1)

    def armed_epoch(self):
        g = self.guard
        if (g is not None and time.monotonic()-self.guard_at <= .3
                and g.get('authority_state') == 'ARMED_MANUAL' and g.get('command_mode') == 'EXTERNAL'
                and type(g.get('authority_epoch')) is int and g['authority_epoch'] >= 0
                and self.count_publishers('/control/state') == 1
                and self.runtime_allows(g['authority_epoch'])):
            return g['authority_epoch']
        return None

    def check_goal_authority(self):
        if self.active and self.armed_epoch() != self.goal_epoch:
            self.fail('motion_guard_authority_lost')

    def check_inputs(self):
        """Raise ValueError naming the first missing input; TF errors become ValueError too."""
        c = self.cfg
        now = self.get_clock().now().nanoseconds*1e-9
        self.localization.check()
        o = self.odom
        if self.count_publishers(c['odom_topic']) != 1:
            raise ValueError('missing_or_multiple_odometry')
        if (o is None or time.monotonic()-self.odom_at > c['odom_timeout_s'] or seconds(o.header.stamp) <= 0
                or not 0 <= now-seconds(o.header.stamp) <= c['odom_timeout_s']
                or o.header.frame_id != c['odom_frame'] or o.child_frame_id != c['base_frame']):
            raise ValueError('odometry_stale_or_frame_mismatch')
        try:
            latest = self.buffer.lookup_transform(c['map_frame'], c['base_frame'], Time())
        except TransformException as exc:
            raise ValueError('localization_tf_unavailable') from exc
        age = now-seconds(latest.header.stamp)
        if seconds(latest.header.stamp) <= 0 or not 0 <= age <= c['odom_timeout_s']:
            raise ValueError('localization_tf_stale')
        if not self.client.server_is_ready():
            raise ValueError('nav2_action_unavailable')

    def on_goal(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        try:
            goal_xy_yaw(msg.header.frame_id, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w), self.cfg['map_frame'])
            if self.fault:
                raise ValueError('navigator_fault_call_cancel_goal_first')
            epoch = self.armed_epoch()
            if epoch is None:
                raise ValueError('authorize_motion_guard_external_first' if not self.cfg['runtime_state_topic']
                                 else 'select_navigation_mode_first')
            self.check_inputs()
        except ValueError as exc:
            self.reason = 'goal_rejected:'+str(exc)
            self.get_logger().warning(self.reason)
            return
        goal = PoseStamped()
        goal.header.frame_id = self.cfg['map_frame']
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = p.x, p.y
        goal.pose.orientation = q
        self.goal_epoch = epoch
        self.retries, self.retry_at = 0, 0.
        self.requested, self.active, self.reason = goal, True, 'goal_received'
        self.cancel()  # A running goal finishes (canceled) before the new one is sent.

    def cancel(self):
        if self.goal_handle is not None and not self.canceling:
            self.canceling = True
            self.goal_handle.cancel_goal_async()

    def fail(self, reason):
        self.active, self.fault, self.reason, self.requested = False, True, reason, None
        self.goal_epoch = None
        self.cancel()

    def cancel_service(self, request, response):
        del request
        self.active, self.fault, self.requested, self.reason = False, False, None, 'operator_cancel'
        self.goal_epoch = None
        self.cancel()
        response.success, response.message = True, 'Goal canceled; new goals need an armed EXTERNAL guard'
        return response

    def accepted(self, future):
        self.pending = None
        try:
            self.goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001 - any send failure stops navigation
            self.fail('goal_send_failed:'+str(exc))
            return
        if not self.goal_handle.accepted:
            self.goal_handle = None
            self.fail('goal_rejected_by_nav2')
            return
        self.goal_handle.get_result_async().add_done_callback(self.finished)
        self.check_goal_authority()
        if not self.active or self.requested is not None:
            self.cancel()

    def finished(self, future):
        canceled = self.canceling
        self.goal_handle, self.canceling = None, False
        try:
            status = future.result().status
        except Exception as exc:  # noqa: BLE001
            self.fail('goal_result_failed:'+str(exc))
            return
        if canceled and self.requested is not None:
            return  # tick sends the newer goal
        if (self.cfg['retry_aborted_goal'] and self.active and not canceled
                and status == GoalStatus.STATUS_ABORTED and self.current is not None
                and self.armed_epoch() == self.goal_epoch and self.retries < 2):
            # A completed Nav2 abort can be retried under the same authorization. While
            # waiting, publish allow_motion=false so the adapter issues fresh zeros.
            # An authority or localization loss still takes the existing fault path.
            self.retries += 1
            self.reason = f'goal_retry:{self.retries}'
            self.retry_at = time.monotonic() + .7
            self.requested = self.current
            return
        self.current = None
        if self.active and not canceled:
            self.active = False
            self.goal_epoch = None
            # A planning/controller failure is not a safety fault: stop and wait for a new goal.
            self.reason = 'goal_reached' if status == GoalStatus.STATUS_SUCCEEDED else 'goal_failed:'+str(status)

    def feedback(self, message):
        value = float(message.feedback.distance_remaining)
        self.distance_remaining = value if math.isfinite(value) else None

    def tick(self):
        ready = False
        try:
            self.check_inputs()
            ready = True
        except ValueError as exc:
            if self.active:
                self.fail(str(exc))
        self.check_goal_authority()
        if (self.active and ready and self.requested is not None and self.goal_handle is None
                and self.pending is None and not self.canceling and time.monotonic() >= self.retry_at):
            request = NavigateToPose.Goal()
            request.pose, self.current, self.requested = self.requested, self.requested, None
            self.distance_remaining, self.reason = None, 'navigating'
            self.pending = self.client.send_goal_async(request, feedback_callback=self.feedback)
            self.pending.add_done_callback(self.accepted)
        if self.current is not None and self.active:
            self.goal_pub.publish(self.current)
        allow = (self.active and ready and self.goal_handle is not None and not self.canceling
                 and self.requested is None)
        self.pub.publish(String(data=json.dumps(dict(
            stamp_ns=self.get_clock().now().nanoseconds, task='goal', active=self.active, fault=self.fault,
            ready=ready, armed_epoch=self.armed_epoch(), allow_motion=allow, reason=self.reason, distance_remaining=self.distance_remaining))))

    def destroy_node(self):
        self.active = False
        self.cancel()
        return super().destroy_node()


def main(args=None):
    def terminate(signum, frame):
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, terminate)
    signal.signal(signal.SIGTERM, terminate)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = GoalNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
