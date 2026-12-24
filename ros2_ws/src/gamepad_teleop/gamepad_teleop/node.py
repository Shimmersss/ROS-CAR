"""Gamepad manual control through the demo runtime's ROS_CONTROL mode.

/joy (joy_node) -> TeleopLogic -> /robot/cmd_vel (TwistStamped, 20 Hz). The runtime manager
owns /chassis/cmd_vel, the guard's EXTERNAL epoch and its authorization; this node never
touches /cmd_vel or /chassis/cmd_vel. Operator combos:
  deadman+START : /robot/set_mode ROS_CONTROL (the runtime selects EXTERNAL and authorizes)
  B             : /robot/stop (also stops FOLLOW or any other demo mode)
  BACK          : /control/estop (latched)
  deadman+reset_button pressed (optional, A in the demo) : reset the guard's latched
                  ESTOP (/control/reset_estop) or FAULT (/control/reset_fault) as /control/state
                  reports it; the guard returns to DISARMED and nothing is re-armed
  deadman+follow_button (optional) : /robot/set_mode <follow_mode> (FOLLOW in the demo runtime,
                                     NAVIGATION in the navigation entry's runtime)
  deadman+D-pad up/down held save_map_hold_s (optional) : /navigation/save_map; the outcome is
                  published on /gamepad/map_save for the announcer, motion is unaffected
The /robot/cmd_vel publisher exists only while the gamepad owns ROS_CONTROL, so it never
counts as a duplicate producer for another /robot/cmd_vel client. Lost or malformed /joy
while owning -> zero and /robot/stop.
"""
import json
import math
import signal
import time
from dataclasses import fields

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Joy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from demo_interfaces.srv import SetRuntimeMode

from .logic import MAX_JOY_AGE_NS, DriveWatchdog, GamepadConfig, TeleopLogic

# A gamepad gap only outputs zero. Driving continues with the next good sample while LB is held, needs a
# neutral throttle after RESUME_GAP_S, and leaves ROS_CONTROL after LOSS_STOP_S; user 2026-12-23.
RESUME_GAP_S = 1.0
LOSS_STOP_S = 5.0
STATE_TIMEOUT_S = 1.0     # /robot/state is published at 20 Hz
STATE_SETTLE_S = 0.5      # after set_mode returns, /robot/state may still show STARTING
MODE_CALL_TIMEOUT_S = 60.  # FOLLOW may start camera and models
SAVE_MAP_TIMEOUT_S = 30.


class GamepadTeleop(Node):
    def __init__(self, **kwargs):
        super().__init__('gamepad_teleop', **kwargs)
        read_only = ParameterDescriptor(read_only=True)
        for field in fields(GamepadConfig):
            self.declare_parameter(field.name, getattr(GamepadConfig(), field.name), read_only)
        for name, value in (('request_topic', '/robot/cmd_vel'), ('joy_topic', '/joy'),
                            ('base_frame', 'base_link'), ('follow_mode', 'FOLLOW'),
                            ('estop_service', '/control/estop'),
                            ('reset_estop_service', '/control/reset_estop'),
                            ('reset_fault_service', '/control/reset_fault'),
                            ('save_map_service', '/navigation/save_map'),
                            ('control_state_topic', '/control/state')):
            self.declare_parameter(name, value, read_only)
        self.follow_mode = self.get_parameter('follow_mode').value
        if self.follow_mode not in ('FOLLOW', 'NAVIGATION'):
            raise ValueError('follow_mode must be FOLLOW or NAVIGATION')
        self.cfg = GamepadConfig.from_mapping({f.name: self.get_parameter(f.name).value
                                               for f in fields(GamepadConfig)})
        self.logic = TeleopLogic(self.cfg)
        self.watchdog = DriveWatchdog()
        self.good_at, self.paused = -math.inf, False
        self.topic = self.get_parameter('request_topic').value
        if self.topic in ('/cmd_vel', '/chassis/cmd_vel', '/control/cmd_vel_request'):
            raise ValueError('Gamepad requests go to the runtime facade, never a guard input or /cmd_vel')
        self.base_frame = self.get_parameter('base_frame').value
        self.state, self.state_at = {}, -math.inf
        self.control, self.control_at = {}, -math.inf
        self.pub = None            # exists only while the gamepad owns ROS_CONTROL
        self.owning = False        # ROS_CONTROL requested or active on our behalf
        self.mode_call = None      # (label, deadline) of an outstanding /robot/set_mode
        self.save_call = None      # deadline of an outstanding map save
        self.scan_recovery = None
        self.drive_ready = False
        self.settle_until = -math.inf
        group = ReentrantCallbackGroup()
        self.create_subscription(Joy, self.get_parameter('joy_topic').value, self.on_joy, 10)
        self.create_subscription(String, '/robot/state', self.on_state, 10)
        self.create_subscription(String, self.get_parameter('control_state_topic').value, self.on_control, 10)
        self.mode_client = self.create_client(SetRuntimeMode, '/robot/set_mode', callback_group=group)
        self.map_client = self.create_client(Trigger, '/robot/new_map', callback_group=group)
        self.loc_client = self.create_client(Trigger, '/robot/relocalize', callback_group=group)
        self.stop_client = self.create_client(Trigger, '/robot/stop', callback_group=group)
        self.estop_client = self.create_client(Trigger, self.get_parameter('estop_service').value, callback_group=group)
        self.scan_recovery_client = self.create_client(Trigger, '/control/recover_scan_fault', callback_group=group)
        self.reset_clients = {
            'ESTOP': self.create_client(Trigger, self.get_parameter('reset_estop_service').value, callback_group=group),
            'FAULT': self.create_client(Trigger, self.get_parameter('reset_fault_service').value, callback_group=group)}
        self.save_client = self.create_client(Trigger, self.get_parameter('save_map_service').value, callback_group=group)
        self.gear_pub = (self.create_publisher(String, '/navigation/gear_request', 1)
                         if self.cfg.nav_gears else None)
        if self.gear_pub is not None:
            self.create_subscription(String, '/gamepad/web_gear', self.web_gear, 1)
        self.save_pub = self.create_publisher(String, '/gamepad/map_save', 10)
        self.timer = self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        cfg = self.cfg
        self.get_logger().info(
            f'Gamepad ready: hold button {cfg.deadman_button} + press {cfg.arm_button} for ROS_CONTROL; '
            f'button {cfg.stop_button} stop, {cfg.estop_button} ESTOP'
            + (f', {cfg.deadman_button}+{cfg.follow_button} {self.follow_mode}' if cfg.follow_button >= 0 else '')
            + (f', {cfg.deadman_button}+{cfg.navigation_button} NAVIGATION' if cfg.navigation_button >= 0 else '')
            + (f', {cfg.deadman_button}+{cfg.reset_button} RESET'
               if cfg.reset_button >= 0 else '')
            + (f', hold {cfg.deadman_button}+axis {cfg.map_action_axis} 1 s LEFT RELOCALIZE / RIGHT NEW MAP'
               if cfg.map_action_axis >= 0 else '')
            + (f', hold {cfg.deadman_button}+axis {cfg.save_map_axis} {cfg.save_map_hold_s:g} s SAVE MAP'
               if cfg.save_map_axis >= 0 else ''))

    # --- inputs -------------------------------------------------------------------------
    def on_state(self, message):
        try:
            value = json.loads(message.data)
            if not isinstance(value, dict):
                raise ValueError
            self.state, self.state_at = value, time.monotonic()
        except (TypeError, ValueError):
            self.state, self.state_at = {}, -math.inf

    def on_control(self, message):
        try:
            value = json.loads(message.data)
            if not isinstance(value, dict):
                raise ValueError
            self.control, self.control_at = value, time.monotonic()
        except (TypeError, ValueError):
            self.control, self.control_at = {}, -math.inf

    def reset_latch(self):
        """Reset whichever latch the guard reports; a stale or unlatched state resets nothing."""
        if time.monotonic() - self.control_at > STATE_TIMEOUT_S:
            self.get_logger().error('RESET: guard state unavailable; nothing reset')
            return
        latch = self.control.get('authority_state')
        if latch not in self.reset_clients:
            self.get_logger().info(f'RESET: guard is {latch}; nothing to reset')
            return
        self.release('RESET')
        self.call(self.reset_clients[latch], Trigger.Request(), 'RESET ' + latch)

    def web_gear(self, message):
        # Keep the unique gear producer. Never restamp or rebind a web request.
        now = time.monotonic()
        if (self.owning or self.mode_call or self.state.get('mapping')
                or self.runtime(now) != ('NAVIGATION', 'ACTIVE')):
            return
        try:
            request = json.loads(message.data)
            if (isinstance(request, dict) and type(request.get('epoch')) is int
                    and request['epoch'] == self.state.get('authority_epoch')
                    and type(request.get('stamp_ns')) is int
                    and 0 <= self.get_clock().now().nanoseconds - request['stamp_ns'] <= 300_000_000):
                self.gear_pub.publish(message)
        except ValueError:
            return

    def input_fault(self, reason, detail):
        self.scan_recovery = None
        # Require new release edges for mode changes. Preserve emergency buttons.
        self.logic.released.intersection_update((self.cfg.estop_button, self.cfg.stop_button))
        self.logic.update([], [], time.monotonic())
        if self.owning:
            self.get_logger().error(f'Gamepad input unsafe: {reason}; stopping ROS_CONTROL ({detail})')
            self.release(reason)
            self.call(self.stop_client, Trigger.Request(), 'STOP(' + reason + ')')

    def pause_drive(self, detail):
        self.logic.released.intersection_update((self.cfg.estop_button, self.cfg.stop_button))
        self.logic.reset_output()
        if not self.paused:
            self.paused = True
            self.get_logger().warning(f'Gamepad data late, zero until it returns ({detail})')

    def on_joy(self, message):
        now = time.monotonic()
        continuous = self.logic.fresh(now)
        stamp = message.header.stamp
        stamp_ns = stamp.sec*1_000_000_000 + stamp.nanosec
        clock_ns = self.get_clock().now().nanoseconds
        previous_ns = self.watchdog.last_stamp
        gap = now - self.logic.joy_at
        valid_stamp = self.watchdog.valid_stamp(stamp_ns, clock_ns)
        events = self.logic.update(message.axes, message.buttons, now)
        lost = now - self.good_at
        if self.logic.valid and self.owning and lost <= LOSS_STOP_S and (not valid_stamp or not continuous):
            self.pause_drive(f'gap_ms={gap*1000:.1f} age_ms={(clock_ns-stamp_ns)/1e6:.1f}')
            events = [event for event in events if event in ('STOP', 'ESTOP')]
        elif (not valid_stamp or not self.logic.valid or (self.owning and not continuous)):
            self.input_fault('joy_timestamp' if not valid_stamp else 'joy_lost',
                             f'source=callback gap_ms={gap*1000:.1f} '
                             f'age_ms={(clock_ns-stamp_ns)/1e6:.1f} '
                             f'stamp_delta_ms={(stamp_ns-previous_ns)/1e6:.1f} '
                             f'valid_axes_buttons={self.logic.valid}')
            events = [event for event in events if event in ('STOP', 'ESTOP')]
        if valid_stamp and self.logic.valid:
            self.good_at, self.paused = now, False
        # Held LB is fine. Never inherit throttle from a pending handover or reconnect.
        if ((lost > RESUME_GAP_S if self.owning else not continuous) or not self.logic.valid or not self.owning
                or not self.active(now) or self.mode_call is not None
                or not self.logic.deadman(now)):
            self.drive_ready = False
        elif self.logic.throttle_idle():
            self.drive_ready = True
        if not self.drive_ready:
            self.logic.reset_output()
        if self.scan_recovery is not None and (
                not self.logic.deadman(now) or not self.logic.throttle_idle()):
            self.scan_recovery = None
        for event in events:
            if event == 'ESTOP':
                self.release('ESTOP')
                self.call(self.estop_client, Trigger.Request(), 'ESTOP')
            elif event == 'STOP':
                self.release('STOP')
                self.call(self.stop_client, Trigger.Request(), 'STOP')
            elif event in ('RELOCALIZE', 'NEW_MAP'):
                if self.save_call is not None and now < self.save_call:
                    self.get_logger().warning('Map save in progress')
                    continue
                self.release(event)
                client = self.loc_client if event == 'RELOCALIZE' else self.map_client
                if not self.call(client, Trigger.Request(), event):
                    self.call(self.stop_client, Trigger.Request(), 'STOP')
            elif event == 'ARM':
                self.request_manual()
            elif event == 'FOLLOW':
                self.release(self.follow_mode)
                self.request_mode(self.follow_mode)
            elif event == 'NAVIGATION':
                self.release('NAVIGATION')
                self.request_mode('NAVIGATION')
            elif event == 'RESET':
                self.reset_latch()
            elif event == 'SAVE_MAP':
                self.save_map()
            elif (event == 'GEAR' and self.gear_pub is not None and continuous
                  and not self.owning and self.mode_call is None and not self.state.get('mapping', False)
                  and self.runtime(now) == ('NAVIGATION', 'ACTIVE')):
                epoch = self.state.get('authority_epoch')
                if type(epoch) is int:
                    self.gear_pub.publish(String(data=json.dumps(dict(
                        stamp_ns=self.get_clock().now().nanoseconds, epoch=epoch))))
            elif event == 'GEAR' and self.cfg.high_gear_enabled and self.owning and self.active(now):
                self.logic.cycle_gear()
                self.get_logger().info('Gamepad gear: ' + ('low', 'medium', 'high')[self.logic.gear])

    def save_map(self):
        """Ask the mapping stack to save; never touches ownership, modes or motion."""
        now = time.monotonic()
        if self.save_call is not None and now < self.save_call:
            self.get_logger().info('SAVE MAP: previous save still running')
            return
        deadline = self.save_call = now + SAVE_MAP_TIMEOUT_S

        def report(ok, message):
            self.save_pub.publish(String(data=json.dumps(dict(ok=ok, message=message))))

        def saved(result):
            if self.save_call == deadline:
                self.save_call = None
            report(bool(result is not None and result.success),
                   result.message if result is not None else 'call failed')

        if not self.call(self.save_client, Trigger.Request(), 'SAVE MAP', saved):
            self.save_call = None
            report(False, 'unavailable')  # the service exists only while MID360 mapping runs

    # --- runtime state ----------------------------------------------------------------------
    def runtime(self, now):
        if now - self.state_at > STATE_TIMEOUT_S:
            return None, None
        return self.state.get('mode'), self.state.get('phase')

    def active(self, now):
        return self.runtime(now) == ('ROS_CONTROL', 'ACTIVE')

    # --- ownership ----------------------------------------------------------------------------
    def request_manual(self):
        now = time.monotonic()
        if self.scan_recovery is not None:
            return
        if (now-self.control_at > STATE_TIMEOUT_S or self.control.get('authority_state') != 'FAULT'
                or self.control.get('authority_reason') not in ('scan_timeout', 'scan_timestamp')
                or self.runtime(now) != ('IDLE', 'IDLE') or self.state.get('guard') != 'lidar'
                or self.state.get('module') != 'NAVIGATION'):
            self.request_mode('ROS_CONTROL')
            return
        self.release('scan recovery')
        pending = self.scan_recovery = (now + STATE_TIMEOUT_S,)

        def recovered(result):
            if self.scan_recovery is not pending:
                return
            self.scan_recovery = None
            now = time.monotonic()
            if (result is not None and result.success and now <= pending[0]
                    and self.runtime(now) == ('IDLE', 'IDLE')
                    and self.logic.deadman(now) and self.logic.throttle_idle()):
                self.request_mode('ROS_CONTROL')

        if not self.call(self.scan_recovery_client, Trigger.Request(), 'SCAN FAULT RESET', recovered):
            self.scan_recovery = None

    def request_mode(self, mode):
        now = time.monotonic()
        if self.mode_call is not None and now < self.mode_call[1]:
            if mode != 'ROS_CONTROL' or self.mode_call[0] == 'ROS_CONTROL':
                self.get_logger().info(f'{mode}: previous /robot/set_mode still running')
                return
        if mode == 'ROS_CONTROL':
            if self.owning and self.active(now):
                self.get_logger().info('ROS_CONTROL already active')
                return
            # Publisher first: the runtime counts /robot/cmd_vel producers once ACTIVE.
            self.take()
            self.drive_ready = False
        pending = self.mode_call = (mode, now + MODE_CALL_TIMEOUT_S)
        def done(result):
            if self.mode_call is not pending:
                return
            self.mode_call = None
            self.settle_until = time.monotonic() + STATE_SETTLE_S
            if mode == 'ROS_CONTROL' and (result is None or not result.success):
                self.release('ROS_CONTROL failed')
            elif mode == 'ROS_CONTROL' and self.owning:
                self.drive_ready = False
                self.get_logger().warning('ROS_CONTROL active: hold LB and move the throttle to drive')
        if not self.call(self.mode_client, SetRuntimeMode.Request(mode=mode), mode, done,
                         lambda r: f'mode={r.mode} {r.detail}'):
            self.mode_call = None
            if mode == 'ROS_CONTROL':
                self.release('set_mode unavailable')

    def take(self):
        self.logic.gear = 0
        self.logic.reset_output()
        if self.pub is None:
            self.pub = self.create_publisher(TwistStamped, self.topic, 1)
        self.owning = True

    def release(self, reason):
        if self.pub is not None:
            self.publish(0., 0.)
            self.destroy_publisher(self.pub)
            self.pub = None
            self.get_logger().info(f'Released {self.topic} ({reason})')
        self.owning = False
        self.scan_recovery = None
        self.drive_ready = False
        self.logic.gear = 0
        self.logic.reset_output()

    # --- service helper -------------------------------------------------------------------
    def call(self, client, request, label, then=None, describe=None):
        if not client.service_is_ready():
            self.get_logger().error(f'{label}: service {client.srv_name} unavailable')
            return False
        future = client.call_async(request)
        def done(fut):
            result = None
            try:
                result = fut.result()
                text = describe(result) if describe else getattr(result, 'message', '')
                # rclpy forbids one call site switching severity, so keep two calls.
                if result.success:
                    self.get_logger().info(f'{label}: success=True {text}')
                else:
                    self.get_logger().error(f'{label}: success=False {text}')
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f'{label}: {exc}')
            if then is not None:
                then(result)
        future.add_done_callback(done)
        return True

    # --- 20 Hz output -----------------------------------------------------------------------
    def tick(self):
        now = time.monotonic()
        if self.owning:
            fresh = self.logic.fresh(now)
            age_ns = self.get_clock().now().nanoseconds - self.watchdog.last_stamp
            if not fresh or not 0 <= age_ns <= MAX_JOY_AGE_NS:
                detail = (f'source=timer cause={"input_stamp" if fresh else "input_timeout"} '
                          f'gap_ms={(now-self.good_at)*1000:.1f} age_ms={age_ns/1e6:.1f}')
                if now - self.good_at > LOSS_STOP_S:
                    self.input_fault('joy_lost', detail)
                    return
                self.pause_drive(detail)
        if self.scan_recovery is not None and (now > self.scan_recovery[0]
                or not self.logic.deadman(now) or not self.logic.throttle_idle()):
            self.scan_recovery = None
        mode, phase = self.runtime(now)
        pending = self.mode_call is not None and self.mode_call[0] == 'ROS_CONTROL'
        if (self.owning and not pending and now >= self.settle_until
                and (mode, phase) != ('ROS_CONTROL', 'ACTIVE')):
            # Runtime left ROS_CONTROL (voice/API stop, conflict, fault) or its state went stale.
            self.release(f'runtime {mode}/{phase}')
        if self.pub is None:
            return
        if self.active(now) and self.logic.deadman(now) and self.drive_ready and not self.paused:
            v, w = self.logic.velocity(now)
        else:
            self.logic.reset_output()
            v, w = 0., 0.
        self.publish(v, w)

    def publish(self, v, w):
        if self.pub is None:
            return
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self.pub.publish(msg)

    def shutdown_stop(self):
        """Best effort: leave the demo stopped rather than coasting on the runtime's zero fill."""
        self.timer.cancel()
        if not rclpy.ok(context=self.context):
            return
        owned = self.owning
        self.release('shutdown')
        if owned and self.stop_client.service_is_ready():
            future = self.stop_client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.)


def main(args=None):
    stopping = []

    def terminate(signum, frame):
        stopping.append(signum)
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, terminate)
    signal.signal(signal.SIGTERM, terminate)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = GamepadTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError:
        # A stop signal inside rclpy's take_message surfaces as RuntimeError (see motion_guard).
        if not stopping:
            raise
    finally:
        try:
            node.shutdown_stop()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
