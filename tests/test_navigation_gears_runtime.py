"""Isolated ROS: gamepad to adapter, speed limit, request and spoken gear. No hardware."""
import json
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav2_msgs.msg import SpeedLimit
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Joy
from std_msgs.msg import String
from gamepad_teleop.node import GamepadTeleop
from navigation_bringup.velocity_adapter import VelocityAdapter
from roscar_api.announcements import PhaseAnnouncements
from roscar_interfaces.srv import SayText


def params(**values):
    return [Parameter(k, value=v) for k, v in values.items()]


def main():
    assert os.getenv('ROS_DOMAIN_ID') == '183' and os.getenv('ROS_LOCALHOST_ONLY') == '1'
    rclpy.init()
    probe = Node('gear_test')
    pad = GamepadTeleop(parameter_overrides=params(nav_gears=True, high_gear_enabled=False))
    adapter = VelocityAdapter(parameter_overrides=params(
        nav_gears=True, output_topic='/navigation/cmd_vel_request', min_turn_radius_m=.4,
        max_angular_rps=.35, command_loss_s=.5, hold_on_gap='--hold' in sys.argv))
    speaker = PhaseAnnouncements()
    executor = SingleThreadedExecutor()
    for node in (probe, pad, adapter, speaker):
        executor.add_node(node)
    requests, speech, limits, shifts = [], [], [], []
    probe.create_subscription(TwistStamped, '/navigation/cmd_vel_request', requests.append, 10)
    probe.create_subscription(SpeedLimit, '/navigation/speed_limit', limits.append, 10)
    probe.create_subscription(String, '/navigation/gear_request', shifts.append, 10)

    def speak(req, res):
        speech.append(req.text)
        res.success, res.status = True, 'ok'
        return res

    probe.create_service(SayText, '/voice/say', speak)
    joy = probe.create_publisher(Joy, '/joy', 1)
    runtime = probe.create_publisher(String, '/robot/state', 1)
    status = probe.create_publisher(String, '/navigation/state', 1)
    raw = probe.create_publisher(Twist, '/navigation/cmd_vel_raw', 1)
    buttons, epoch, velocity, angular, moving = [0]*11, 17, .5, .2, True

    def tick():
        t = probe.get_clock().now().nanoseconds
        runtime.publish(String(data=json.dumps(dict(mode='NAVIGATION', phase='ACTIVE', authority_epoch=epoch))))
        status.publish(String(data=json.dumps(dict(task='goal', stamp_ns=t, active=moving, ready=True,
                                                 allow_motion=moving, fault=False, armed_epoch=epoch))))
        sample = Joy(axes=[0.]*8, buttons=buttons)
        sample.header.stamp = probe.get_clock().now().to_msg()
        joy.publish(sample)
        m = Twist()
        m.linear.x, m.angular.z = velocity, angular
        raw.publish(m)

    probe.create_timer(.05, tick)

    def spin(seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=.02)

    def expect(speed):
        assert requests and abs(requests[-1].twist.linear.x-speed) < 1e-6, requests[-1]
        assert requests[-1].header.stamp.sec > 0
        assert limits and limits[-1].speed_limit == speed and not limits[-1].percentage, limits[-1]
        assert not adapter.gap_failed

    try:
        spin(2.)
        expect(.3)
        buttons[4] = 1
        for i, (speed, name) in enumerate(((.5, '高速'), (.1, '低速'), (.3, '中速')), 1):
            buttons[5] = 1
            spin(.95)
            expect(speed)
            assert abs(requests[-1].twist.angular.z-.4*speed) < 1e-6
            assert len(shifts) == i and name in speech[-1], (shifts, speech)
            buttons[5] = 0
            spin(.15)
        assert len([t for t in speech if '速档' in t]) == 3
        assert probe.count_publishers('/robot/cmd_vel') == 0
        adapter.shift(shifts[-1])
        assert adapter.gear == 1  # repeat
        velocity, angular = .5, 1.
        spin(.35)
        assert abs(requests[-1].twist.linear.x-.175) < 1e-6
        velocity, angular = -.4, -.2
        spin(.3)
        assert abs(requests[-1].twist.linear.x+.1) < 1e-6
        velocity, angular = .08, .0
        spin(.4)
        assert requests[-1].twist.linear.x == .08
        moving = False
        buttons[5] = 1
        spin(.3)
        assert requests[-1].twist.linear.x == 0. and adapter.gear == 2
        epoch = 18
        spin(.3)
        assert adapter.gear == 1 and requests[-1].twist.linear.x == 0.
        assert all(probe.count_publishers(t) == 0 for t in ('/cmd_vel', '/chassis/cmd_vel'))
        print('PASS gear shifts, no hold repeats, curve, reverse, approach, idle and new epoch:', speech)
    finally:
        executor.shutdown()
        for node in (probe, pad, adapter, speaker):
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
