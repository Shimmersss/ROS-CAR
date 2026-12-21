"""Actual guard + navigation runtime + gamepad node + goal navigator, synthetic /joy and a stand-in
for the Nav2 velocity adapter output; never a hardware or Nav2 test."""
import os
import tempfile
import threading
import time
from unittest.mock import patch
import rclpy
from rclpy.clock import ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from geometry_msgs.msg import Twist, TwistStamped, PoseStamped
from sensor_msgs.msg import Joy
from std_msgs.msg import String
from motion_guard.node import MotionGuard
from demo_motion.nav_runtime_node import NavRuntime
from gamepad_teleop.node import GamepadTeleop
from navigation_bringup.goal_navigator import GoalNavigator

assert os.environ.get('ROS_DOMAIN_ID') == '230' and os.environ.get('ROS_LOCALHOST_ONLY') == '1'


class TestClock:  # one monotonic clock for every in-process node (the VM wall clock can step)
    def now(self):
        return Time(nanoseconds=time.monotonic_ns(), clock_type=ClockType.ROS_TIME)


rclpy.init()
test_clock = TestClock()
clock_patch = patch.object(Node, 'get_clock', return_value=test_clock)
clock_patch.start()
executor = MultiThreadedExecutor(num_threads=8)
probe = Node('nav_gamepad_probe'); executor.add_node(probe)
tmp = tempfile.TemporaryDirectory()
params = lambda **kw: [Parameter(k, value=v) for k, v in kw.items()]
guard = MotionGuard(parameter_overrides=params(motion_enabled=True, geometry_confirmed=True, mount_calibrated=True,
    stopping_model_confirmed=True, emergency_kws_required=False, radar_required=False, expected_source='yolo',
    target_frame='camera_color_optical_frame', command_mode='IDLE', request_timeout_s=.5, estop_latch_path=tmp.name + '/latch.json'))
runtime = NavRuntime()
pad = GamepadTeleop(parameter_overrides=params(follow_button=3, follow_mode='NAVIGATION'))
navigator = GoalNavigator(parameter_overrides=params(runtime_state_topic='/robot/state'))
for node in (guard, runtime, pad, navigator):
    executor.add_node(node)
spin_thread = threading.Thread(target=executor.spin, daemon=True)
spin_thread.start()
vel = []; probe.create_subscription(Twist, '/cmd_vel', vel.append, 10)
nav_state = []; probe.create_subscription(String, '/navigation/state', nav_state.append, 10)
joy_pub = probe.create_publisher(Joy, '/joy', 10)
adapter_pub = probe.create_publisher(TwistStamped, '/navigation/cmd_vel_request', 1)  # Nav2 adapter stand-in
goal_pub = probe.create_publisher(PoseStamped, '/navigation/goal_pose', 1)
pad_state = {'axes': [0., 0., 1., 0., 0., 1., 0., 0.], 'buttons': [0] * 11}
adapter = {'v': .1}
stop_flag = threading.Event()


def loops():  # joy_node autorepeat and the adapter both run at 20 Hz
    while not stop_flag.wait(.05):
        m = Joy(); m.header.stamp = probe.get_clock().now().to_msg()
        m.axes, m.buttons = list(pad_state['axes']), list(pad_state['buttons'])
        joy_pub.publish(m)
        t = TwistStamped()
        t.header.frame_id = 'base_link'
        if adapter['v'] is not None:
            t.header.stamp = probe.get_clock().now().to_msg()
            t.twist.linear.x = adapter['v']
        adapter_pub.publish(t)


loop_thread = threading.Thread(target=loops, daemon=True)
loop_thread.start()
LB, START, B, Y = 4, 7, 1, 3


def press(*held, linear=0.):
    pad_state['buttons'] = [1 if i in held else 0 for i in range(11)]
    pad_state['axes'][1] = linear
    time.sleep(.2)


def until(test, timeout=10):
    end = time.monotonic() + timeout
    while not test():
        assert time.monotonic() < end, (runtime.mode, runtime.phase, runtime.detail, guard.authority.state,
                                        guard.authority.reason, guard.last_fault, nav_state[-1:] and nav_state[-1].data)
        time.sleep(.03)


def reason():
    import json
    return json.loads(nav_state[-1].data)['reason'] if nav_state else ''


def send_goal():
    g = PoseStamped(); g.header.frame_id = 'map'; g.pose.position.x = 1.; g.pose.orientation.w = 1.
    goal_pub.publish(g); time.sleep(.3)


try:
    until(lambda: runtime.phase == 'IDLE' and probe.count_publishers('/chassis/cmd_vel') == 1)
    assert probe.count_publishers('/robot/cmd_vel') == 0

    # Gamepad driving (e.g. mapping): the adapter output is ignored, map goals are refused.
    press(LB); press(LB, START); press(LB)
    until(lambda: runtime.mode == 'ROS_CONTROL' and runtime.phase == 'ACTIVE')
    until(lambda: guard.authority.state == 'ARMED_MANUAL')
    press(LB)  # LB stays held through takeover, with no release or timed dwell.
    press(LB, linear=.8)
    until(lambda: vel and vel[-1].linear.x > .03)
    press()
    until(lambda: vel[-1].linear.x == 0.)
    press(LB, linear=-1.)
    assert all(m.linear.x == 0. for m in vel[-3:]), 'do not inherit throttle on LB press'
    press(LB)
    time.sleep(.3)
    assert all(m.linear.x == 0. for m in vel[-5:]), 'adapter output must not pass in ROS_CONTROL'
    press(LB, linear=1.)
    until(lambda: vel and vel[-1].linear.x == .1)
    assert vel[-1].linear.x <= .10 + 1e-9
    press(LB)  # Keep manual ownership without simulating a frozen throttle during goal rejection.
    until(lambda: vel[-1].linear.x == 0.)
    send_goal()
    assert reason() == 'goal_rejected:select_navigation_mode_first', reason()
    epoch_manual = runtime.epoch

    # LB+Y: NAVIGATION with a new epoch; the gamepad gives up its producer, the adapter drives.
    press(LB); press(LB, Y); press()
    until(lambda: runtime.mode == 'NAVIGATION' and runtime.phase == 'ACTIVE')
    until(lambda: guard.authority.state == 'ARMED_MANUAL' and probe.count_publishers('/robot/cmd_vel') == 0)
    assert runtime.epoch != epoch_manual
    until(lambda: vel[-1].linear.x > .05)
    send_goal()
    assert reason().startswith('goal_rejected:') and 'select_navigation_mode' not in reason(), reason()
    press(LB, linear=1.)  # sticks do nothing in NAVIGATION
    time.sleep(.3); assert abs(vel[-1].linear.x-.1) < 1e-6

    # B stops navigation too; afterwards the adapter output is no longer forwarded.
    press(B); press()
    until(lambda: runtime.phase == 'IDLE' and guard.authority.state == 'DISARMED')
    time.sleep(.3); assert vel[-1].linear.x == 0.

    # A second adapter publisher during NAVIGATION is a conflict: stop.
    press(LB); press(LB, Y); press()
    until(lambda: runtime.mode == 'NAVIGATION' and runtime.phase == 'ACTIVE')
    rogue = probe.create_publisher(TwistStamped, '/navigation/cmd_vel_request', 1)
    rogue.publish(TwistStamped())
    until(lambda: runtime.phase == 'IDLE' and runtime.detail == 'navigation_publisher_conflict', 3.)
    probe.destroy_publisher(rogue)
    until(lambda: vel[-1].linear.x == 0.)
    # On navigator cancellation the adapter publishes an unstamped zero.
    until(lambda: probe.count_publishers('/navigation/cmd_vel_request') == 1)
    press(LB); press(LB, Y); press()
    until(lambda: runtime.phase == 'ACTIVE' and vel[-1].linear.x > .05)
    adapter['v'] = None
    until(lambda: guard.authority.state == 'FAULT' and vel[-1].linear.x == 0., .4)
    assert guard.last_fault == 'request_timestamp'
    adapter['v'] = .1
    stopped = len(vel)
    time.sleep(.3)
    assert len(vel) > stopped and all(m.linear.x == m.angular.z == 0. for m in vel[stopped:])
    assert guard.authority.state == 'FAULT'
    print('PASS: invalid stamp stops the previous 0.10 m/s before request timeout and stays latched')
    print('PASS: single /chassis/cmd_vel owner, gamepad ROS_CONTROL ignores the adapter and refuses goals, '
          'LB+Y NAVIGATION forwards the adapter with a new epoch, B stops, publisher conflict stops')
finally:
    stop_flag.set()
    loop_thread.join()
    executor.shutdown()
    spin_thread.join()
    rclpy.shutdown()
    clock_patch.stop()
