"""Actual guard + runtime manager + gamepad node with a synthetic /joy stream; never a hardware test."""
import json
import os
import tempfile
import threading
import time
from pathlib import Path
from unittest.mock import patch
import rclpy
from rclpy.clock import ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from std_srvs.srv import Trigger
from motion_guard.node import MotionGuard
from demo_motion.runtime_node import RuntimeManager
from gamepad_teleop.node import GamepadTeleop

assert os.environ.get('ROS_DOMAIN_ID') == '229' and os.environ.get('ROS_LOCALHOST_ONLY') == '1'


class Module:  # ROS_CONTROL starts no module; any start here is a failure
    def __init__(self, root): self.started = []
    def active(self): return False
    def stop(self): pass
    def start(self, mode): raise AssertionError('ROS_CONTROL must not start a module: ' + mode)


class TestClock:
    # One clock for all in-process nodes. The VM wall clock can step backward
    # during the functional cases. Exercise that separately below.
    offset_ns = 0

    def now(self):
        return Time(nanoseconds=time.monotonic_ns() + self.offset_ns, clock_type=ClockType.ROS_TIME)


rclpy.init()
test_clock = TestClock()
clock_patch = patch.object(Node, 'get_clock', return_value=test_clock)
clock_patch.start()
executor = MultiThreadedExecutor(num_threads=8)
probe = Node('gamepad_probe'); executor.add_node(probe)
tmp = tempfile.TemporaryDirectory()
params = lambda **kw: [Parameter(k, value=v) for k, v in kw.items()]
class InProcessGuard:
    def __init__(self, root):
        self.node = None

    def start(self, profile):
        global guard
        assert profile == 'camera'
        guard = MotionGuard(parameter_overrides=params(motion_enabled=True, geometry_confirmed=True, mount_calibrated=True,
            stopping_model_confirmed=True, emergency_kws_required=False, radar_required=False, expected_source='yolo',
            target_frame='camera_color_optical_frame', command_mode='IDLE', estop_latch_path=tmp.name + '/latch.json',
            external_max_linear_mps=.5, external_max_reverse_mps=.3))
        self.node = guard
        executor.add_node(guard)

    def active(self):
        return self.node is not None

    def stop(self):
        # Teardown is owned by the fixture's executor shutdown.
        assert self.node is None or manager.closing


with patch('demo_motion.runtime_node.ModuleOwner', Module), patch('demo_motion.runtime_node.GuardOwner', InProcessGuard):
    manager = RuntimeManager(parameter_overrides=params(project_root=str(Path(__file__).parents[1])))
executor.add_node(manager)
pad = GamepadTeleop(parameter_overrides=params(high_gear_enabled=True, reset_button=0)); executor.add_node(pad)
spin_thread = threading.Thread(target=executor.spin, daemon=True)
spin_thread.start()
vel = []; probe.create_subscription(Twist, '/cmd_vel', vel.append, 10)
joy_pub = probe.create_publisher(Joy, '/joy', 10)
pad_state = {'axes': [0., 0., 1., 0., 0., 1., 0., 0.], 'buttons': [0] * 11, 'on': True}
stop_flag = threading.Event()


def joy_loop():  # synthetic device samples at 20 Hz
    while not stop_flag.wait(.05):
        if pad_state['on']:
            m = Joy(); m.header.stamp = probe.get_clock().now().to_msg()
            m.axes, m.buttons = list(pad_state['axes']), list(pad_state['buttons'])
            joy_pub.publish(m)


joy_thread = threading.Thread(target=joy_loop, daemon=True)
joy_thread.start()
A, LB, RB, START, B, BACK = 0, 4, 5, 7, 1, 6


def press(*held, linear=0., steer=0.):
    pad_state['buttons'] = [1 if i in held else 0 for i in range(11)]
    pad_state['axes'][1], pad_state['axes'][3] = linear, steer
    time.sleep(.2)


def until(test, timeout=10):
    end = time.monotonic() + timeout
    while not test():
        assert time.monotonic() < end, (manager.mode, manager.phase, manager.detail, guard.authority.state, guard.authority.reason, guard.last_fault, guard.reason)
        time.sleep(.03)


def producers():
    return probe.count_publishers('/robot/cmd_vel')


def arm():
    press(LB); press(LB, START); press(LB)
    until(lambda: manager.mode == 'ROS_CONTROL' and manager.phase == 'ACTIVE')
    until(lambda: guard.authority.state == 'ARMED_MANUAL')
    press(LB)  # LB stays held through takeover, with no release or timed dwell.
    press(LB, linear=.8)
    until(lambda: vel and vel[-1].linear.x > .03)
    press()
    until(lambda: vel[-1].linear.x == 0.)
    press(LB, linear=-1.)
    assert all(m.linear.x == 0. for m in vel[-3:]), 'do not inherit throttle on LB press'
    press(LB)


try:
    until(lambda: manager.phase == 'IDLE')
    assert producers() == 0, 'idle gamepad must not hold a /robot/cmd_vel publisher'
    press(START); press()
    time.sleep(.5); assert manager.mode == 'IDLE', 'START without the deadman must not select a mode'
    press(LB, linear=.8); press(LB, START, linear=.8); press()
    time.sleep(.5); assert manager.mode == 'IDLE', 'arming requires centered sticks'

    arm()
    until(lambda: producers() == 1)
    press(LB, linear=1.)
    until(lambda: vel and vel[-1].linear.x == .1)
    assert vel[-1].linear.x <= .10 + 1e-9
    press(LB, linear=.9, steer=1.)
    until(lambda: vel[-1].angular.z > .1)
    assert vel[-1].angular.z <= vel[-1].linear.x / .4 + 1e-6
    press(LB, RB, linear=1.)
    assert pad.logic.gear == 0
    press(LB); press(LB, RB); press(LB)
    assert pad.logic.gear == 1
    for value in (.65, .76, .88, 1.):
        press(LB, linear=value)
    until(lambda: vel[-1].linear.x == .3)
    press(LB)
    until(lambda: vel[-1].linear.x == 0.)
    press(LB, RB); press(LB)
    assert pad.logic.gear == 2
    for value in (.4, .5, .6, .7, .8, .9, 1.):
        press(LB, linear=value)
    until(lambda: vel[-1].linear.x == .5)
    press(LB)
    until(lambda: vel[-1].linear.x == 0.)
    for value in (-.6, -.72, -.86, -1.):
        press(LB, linear=value)
    until(lambda: vel[-1].linear.x == -.3)
    press(linear=1., steer=1.)  # deadman released
    until(lambda: vel[-1].linear.x == 0. and vel[-1].angular.z == 0., 1.)
    assert manager.mode == 'ROS_CONTROL' and guard.authority.state == 'ARMED_MANUAL'

    press(B); press()
    until(lambda: manager.phase == 'IDLE' and guard.authority.state == 'DISARMED')
    until(lambda: producers() == 0)

    # Real events with steady throttle may continue. Losing events stops
    # both directions even if the last report had LB and throttle held.
    for throttle in (.85, -.85):
        arm()
        press(LB, linear=throttle)
        until(lambda: vel[-1].linear.x * throttle > 0)
        moving = len(vel)
        time.sleep(2.4)
        assert len(vel) > moving + 20 and all(t.linear.x * throttle > 0 for t in vel[moving:])
        pad_state['on'] = False
        until(lambda: vel[-1].linear.x == 0., 1.)
        until(lambda: manager.phase == 'IDLE' and producers() == 0, 7.)
        assert not guard.authority.armed and vel[-1].linear.x == 0.
        stopped = len(vel)
        pad_state['on'] = True
        press(LB, linear=throttle)
        press(LB, linear=-throttle)
        assert len(vel) > stopped and all(t.linear.x == t.angular.z == 0 for t in vel[stopped:])
        press()

    arm()
    assert pad.logic.gear == 0 and guard.safety.max_linear_mps == .2
    press(LB, linear=1.)
    until(lambda: vel[-1].linear.x > 0)
    pad_state['on'] = False  # a short gap: zero, then the held LB and stick drive on
    until(lambda: vel[-1].linear.x == 0., 1.)
    time.sleep(.2)
    assert (manager.mode, manager.phase) == ('ROS_CONTROL', 'ACTIVE') and vel[-1].linear.x == 0.
    pad_state['on'] = True
    until(lambda: vel[-1].linear.x > 0, 1.)
    pad_state['on'] = False  # longer than 1 s: needs a neutral throttle first
    until(lambda: vel[-1].linear.x == 0., 1.)
    time.sleep(1.)
    pad_state['on'] = True; time.sleep(.3)
    assert manager.phase == 'ACTIVE' and vel[-1].linear.x == 0.
    press(LB); press(LB, linear=1.)
    until(lambda: vel[-1].linear.x > 0, 1.)
    pad_state['on'] = False  # unplugged: /joy stops
    until(lambda: vel[-1].linear.x == 0., 1.)
    until(lambda: manager.phase == 'IDLE' and producers() == 0, 7.)
    assert vel[-1].linear.x == 0.
    pad_state['on'] = True; press()

    arm()
    client = probe.create_client(Trigger, '/robot/stop'); assert client.wait_for_service(timeout_sec=3)
    f = client.call_async(Trigger.Request()); until(f.done)  # e.g. a voice/API stop
    until(lambda: manager.phase == 'IDLE' and producers() == 0)

    arm(); press(LB, linear=1.)
    until(lambda: vel[-1].linear.x > 0 and guard.request is not None)
    assert not guard.last_fault, guard.last_fault
    # Step only the receiver clock. A shared rollback also trips the pad's
    # independent watchdog and can disarm before the guard observes skew.
    guard_clock = TestClock()
    guard_clock.offset_ns = -130_000_000
    with patch.object(guard, 'get_clock', return_value=guard_clock):
        until(lambda: guard.authority.state == 'FAULT', .5)
        assert guard.authority.reason == 'request_timestamp', guard.authority.reason
        until(lambda: vel[-1].linear.x == 0. and vel[-1].angular.z == 0., .5)
    time.sleep(.25)
    assert guard.authority.state == 'FAULT' and vel[-1].linear.x == 0.
    press(B); press()
    until(lambda: manager.phase == 'IDLE' and producers() == 0)
    assert guard.authority.state == 'FAULT', 'STOP must preserve the clock fault latch'

    press(BACK); press()
    until(lambda: guard.authority.state == 'ESTOP')
    press(LB); press(LB, START); press()
    time.sleep(1.); assert guard.authority.state == 'ESTOP' and not guard.authority.armed
    # Gamepad reset: A alone is ignored; one LB+A press only disarms (no hold time, 2026-12-14).
    press(A); press()
    time.sleep(.5); assert guard.authority.state == 'ESTOP', 'A without LB must not reset'
    press(LB); press(LB, A)
    until(lambda: guard.authority.state == 'DISARMED', 4.)
    assert guard.authority.reason == 'estop_reset_disarmed' and not guard.authority.armed
    assert manager.mode == 'IDLE' and producers() == 0
    press()
    assert not json.loads(open(tmp.name + '/latch.json').read()).get('estop', True), 'reset must clear the persisted latch'
    arm()  # the operator re-arms explicitly
    press(B); press()
    until(lambda: manager.phase == 'IDLE' and guard.authority.state == 'DISARMED')
    print('PASS: deadman/centered arming, Ackermann-bounded drive, release brakes, B stop, '
          'joy loss stop, external stop releases producer, clock rollback latches a zero-output fault, '
          'BACK latches ESTOP, one LB+A press resets it to DISARMED without arming')
finally:
    stop_flag.set()
    joy_thread.join()
    executor.shutdown()
    spin_thread.join()
    rclpy.shutdown()
    clock_patch.stop()
