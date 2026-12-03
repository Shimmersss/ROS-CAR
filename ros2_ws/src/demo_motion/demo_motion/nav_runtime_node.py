"""Navigation-entry runtime facade: the gamepad's /robot/* contract without the demo modules.

Modes: IDLE, ROS_CONTROL (gamepad requests on /robot/cmd_vel) and NAVIGATION (the navigation
velocity adapter's /navigation/cmd_vel_request). This node is the only /chassis/cmd_vel
publisher, so the two sources never race at the guard. Both motion modes use the guard's
EXTERNAL epoch, explicitly authorized here when an operator asks for the mode; nothing arms
at start. Every transition first cancels the navigation goal and stops the guard; a guard
STOP/ESTOP, a new epoch, a voice stop or stale guard state ends the mode.
"""
import json
import signal
import threading
import time
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from roscar_interfaces.msg import VoiceCommand
from roscar_interfaces.srv import SetControlMode, AuthorizeMotion
from demo_interfaces.srv import SetRuntimeMode
from .runtime import manual_command, validate_nav_mode

NAV_REQUEST = '/navigation/cmd_vel_request'


class NavRuntime(Node):
    def __init__(self, **kwargs):
        super().__init__('nav_runtime_manager', **kwargs)
        read_only = ParameterDescriptor(read_only=True)
        self.limits = dict(max_linear=self.declare_parameter('max_linear_mps', .2, read_only).value,
                           max_angular=self.declare_parameter('max_angular_rps', .5, read_only).value,
                           radius=self.declare_parameter('min_turn_radius_m', .4, read_only).value)
        if not (0 < self.limits['max_linear'] <= .5 and 0 < self.limits['max_angular'] <= 1.
                and .1 <= self.limits['radius'] <= 5.):
            raise ValueError('Manual limits out of range')
        self.mode, self.phase, self.detail = 'IDLE', 'IDLE', ''
        self.epoch = None
        self.control, self.control_at = {}, 0.
        self.sequence = 0
        self.gate = threading.RLock()
        self.operation = threading.Lock()
        self.closing = False
        self.stop_pending = False
        self.manual, self.manual_at = None, 0.
        self.manual_since_ros = float('inf')
        self.group = ReentrantCallbackGroup()
        self.set_control = self.create_client(SetControlMode, '/control/set_mode', callback_group=self.group)
        self.arm = self.create_client(AuthorizeMotion, '/control/authorize', callback_group=self.group)
        self.stop_control = self.create_client(Trigger, '/control/stop', callback_group=self.group)
        self.cancel_goal = self.create_client(Trigger, '/navigation/cancel_goal', callback_group=self.group)
        self.external_pub = self.create_publisher(TwistStamped, '/chassis/cmd_vel', 1)
        self.state_pub = self.create_publisher(String, '/robot/state', 10)
        for topic, callback, typ in [('/control/state', self.on_control, String),
                                     ('/robot/cmd_vel', self.on_manual, TwistStamped),
                                     (NAV_REQUEST, self.on_navigation, TwistStamped),
                                     ('/voice/command', self.on_voice, VoiceCommand)]:
            self.create_subscription(typ, topic, callback, 10, callback_group=self.group)
        self.create_service(SetRuntimeMode, '/robot/set_mode', self.set_mode, callback_group=self.group)
        self.create_service(Trigger, '/robot/stop', self.stop, callback_group=self.group)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.05, self.tick, clock=steady)
        self.create_timer(1., self.watch, callback_group=self.group, clock=steady)

    # --- helpers --------------------------------------------------------------------------
    def check(self, ticket):
        if self.closing or ticket != self.sequence or not rclpy.ok(context=self.context):
            raise RuntimeError('cancelled')

    def until(self, condition, ticket, seconds, reason):
        end = time.monotonic()+seconds
        while not condition():
            self.check(ticket)
            if time.monotonic() >= end:
                raise RuntimeError(reason() if callable(reason) else reason)
            time.sleep(.02)
        self.check(ticket)

    def call(self, client, request, ticket):
        if not client.service_is_ready():
            raise RuntimeError('interface_unavailable:'+client.srv_name)
        with self.gate:  # STOP takes the same gate: an obsolete operation cannot send a late arm.
            self.check(ticket)
            future = client.call_async(request)
        self.until(future.done, ticket, 3., 'interface_timeout:'+client.srv_name)
        return future.result()

    def fresh_control(self):
        return time.monotonic()-self.control_at < .5

    def ticket(self):
        """New generation: zero output now, fire-and-forget STOP and goal cancel."""
        with self.gate:
            self.sequence += 1
            self.manual = None
            for client in (self.cancel_goal, self.stop_control):
                if client.service_is_ready():
                    client.call_async(Trigger.Request())
            return self.sequence

    # --- transitions ------------------------------------------------------------------------
    def clean(self, ticket):
        self.phase, self.epoch, self.manual = 'STOPPING', None, None
        # Without a goal navigator there is no goal to cancel; the guard STOP is mandatory.
        if self.cancel_goal.service_is_ready() and not self.call(self.cancel_goal, Trigger.Request(), ticket).success:
            raise RuntimeError('goal_cancel_failed')
        if not self.call(self.stop_control, Trigger.Request(), ticket).success:
            raise RuntimeError('stop_failed')
        self.until(lambda: self.fresh_control() and self.control.get('command_mode') == 'IDLE',
                   ticket, 5., 'guard_not_idle')
        self.mode, self.phase, self.detail = 'IDLE', 'IDLE', ''

    def activate(self, mode, ticket):
        self.clean(ticket)
        if mode == 'IDLE':
            return
        self.mode, self.phase = mode, 'STARTING'
        if mode == 'NAVIGATION':
            self.until(lambda: self.count_publishers(NAV_REQUEST) == 1, ticket, 5.,
                       'navigation_velocity_adapter_missing')
        result = self.call(self.set_control, SetControlMode.Request(mode='EXTERNAL'), ticket)
        if not result.success:
            raise RuntimeError(result.message)
        epoch = result.authority_epoch
        self.until(lambda: self.fresh_control() and self.control.get('authority_epoch') == epoch
                   and self.control.get('ready'), ticket, 8.,
                   lambda: 'motion_not_ready:'+str(self.control.get('reason', 'unknown')))
        result = self.call(self.arm, AuthorizeMotion.Request(mode='EXTERNAL', authority_epoch=epoch), ticket)
        if not result.success:
            raise RuntimeError('authorize_failed:'+result.message)
        self.until(lambda: self.control.get('authority_epoch') == epoch
                   and self.control.get('authority_state') == 'ARMED_MANUAL',
                   ticket, 2., 'authorization_not_observed')
        with self.gate:
            self.check(ticket)
            self.epoch = epoch
            self.manual_since_ros = self.get_clock().now().nanoseconds*1e-9
            self.phase, self.detail = 'ACTIVE', 'ready'

    def transition(self, mode):
        validate_nav_mode(mode)
        ticket = self.ticket()
        if not self.operation.acquire(timeout=20.):
            raise RuntimeError('previous_operation_still_stopping')
        try:
            self.check(ticket)
            self.activate(mode, ticket)
        except Exception as exc:
            self.phase, self.epoch = 'STOPPING', None
            with self.gate:
                for client in (self.cancel_goal, self.stop_control):
                    if client.service_is_ready():
                        client.call_async(Trigger.Request())
            if ticket == self.sequence:
                self.mode, self.phase, self.detail = 'IDLE', 'IDLE', str(exc)
            raise
        finally:
            self.operation.release()

    def set_mode(self, request, response):
        try:
            validate_nav_mode(request.mode, request.target_id)
            self.transition(request.mode)
            response.success, response.detail = True, self.detail or 'stopped'
        except Exception as exc:  # noqa: BLE001 - every failure is reported to the caller
            response.detail = str(exc)
        response.mode = self.mode
        return response

    def stop(self, request, response):
        del request
        try:
            self.transition('IDLE')
            response.success, response.message = True, 'stopped'
        except Exception as exc:  # noqa: BLE001
            response.message = str(exc)
        return response

    def request_stop(self, reason):
        with self.gate:
            if self.stop_pending or self.phase == 'IDLE':
                return
            self.stop_pending = True
            self.ticket()  # Immediate zero, STOP and goal cancel before waiting for the lock.

        def finish():
            try:
                self.transition('IDLE')
                self.detail = reason
            except Exception as exc:  # noqa: BLE001
                self.detail = str(exc)
            finally:
                self.stop_pending = False
        threading.Thread(target=finish, daemon=True).start()

    # --- inputs -------------------------------------------------------------------------------
    def on_control(self, message):
        try:
            value = json.loads(message.data)
        except (TypeError, ValueError):
            value = None
        self.control, self.control_at = (value, time.monotonic()) if isinstance(value, dict) else ({}, 0.)
        if self.phase == 'ACTIVE':
            if self.control.get('command_mode') == 'IDLE':
                self.request_stop('control_stopped')
            elif self.control.get('authority_epoch') != self.epoch:
                self.request_stop('authority_changed')

    def on_voice(self, message):
        if message.action.upper() in ('STOP', 'DISARM', 'ESTOP', 'EXIT'):
            stamp = message.stamp.sec+message.stamp.nanosec*1e-9
            if 0 <= self.get_clock().now().nanoseconds*1e-9-stamp <= 1.:
                self.request_stop('voice_stop')

    def on_manual(self, message):
        if (self.mode == 'ROS_CONTROL' and self.phase == 'ACTIVE'
                and self.control.get('authority_state') == 'ARMED_MANUAL'):
            if message.header.stamp.sec+message.header.stamp.nanosec*1e-9 < self.manual_since_ros:
                return
            if self.count_publishers('/robot/cmd_vel') != 1:
                self.request_stop('manual_publisher_conflict')
                return
            self.manual, self.manual_at = message, time.monotonic()

    def on_navigation(self, message):
        if self.mode == 'NAVIGATION' and self.phase == 'ACTIVE':
            if self.count_publishers(NAV_REQUEST) != 1:
                self.request_stop('navigation_publisher_conflict')
                return
            # Forward verbatim: the adapter's stamp (or its unknown stamp on a fault) reaches
            # the guard unchanged, so an old command is never refreshed here.
            self.external_pub.publish(message)

    # --- output -------------------------------------------------------------------------------
    def zero(self):
        message = TwistStamped()
        message.header.frame_id = 'base_link'
        message.header.stamp = self.get_clock().now().to_msg()
        return message

    def tick(self):
        if not (self.mode == 'NAVIGATION' and self.phase == 'ACTIVE'):
            output = self.zero()
            message = self.manual
            if (self.mode == 'ROS_CONTROL' and self.phase == 'ACTIVE' and message is not None
                    and time.monotonic()-self.manual_at <= .2):
                t = message.twist
                age = (self.get_clock().now().nanoseconds*1e-9
                       - (message.header.stamp.sec+message.header.stamp.nanosec*1e-9))
                output.twist.linear.x, output.twist.angular.z = manual_command(
                    (t.linear.x, t.linear.y, t.linear.z, t.angular.x, t.angular.y, t.angular.z),
                    age, message.header.frame_id, **self.limits)
            self.external_pub.publish(output)
        self.state_pub.publish(String(data=json.dumps(dict(
            mode=self.mode, phase=self.phase, detail=self.detail, generation=self.sequence,
            authority_epoch=self.epoch, recording=False))))

    def watch(self):
        if self.phase == 'ACTIVE' and time.monotonic()-self.control_at > 1.:
            self.request_stop('control_state_stale')

    def shutdown_stop(self):
        self.closing = True
        if rclpy.ok(context=self.context):
            for client in (self.cancel_goal, self.stop_control):
                if client.service_is_ready():
                    client.call_async(Trigger.Request())
            for _ in range(3):
                self.external_pub.publish(self.zero())


def main(args=None):
    def terminate(signum, frame):
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, terminate)
    signal.signal(signal.SIGTERM, terminate)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = NavRuntime()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.shutdown_stop()
        finally:
            executor.shutdown()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
