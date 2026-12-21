"""Isolated ROS test with real guard/gamepad nodes and synthetic operator input."""
import json
import math
import os
import tempfile
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import String

from demo_interfaces.srv import SetRuntimeMode
from gamepad_teleop.node import GamepadTeleop
from motion_guard.node import MotionGuard


def check_mapping_feedback(guard):
    from dataclasses import replace
    from unittest.mock import patch
    safety = replace(guard.external_safety, max_linear_mps=.20, max_reverse_mps=.10)
    msg = Odometry()
    msg.header.frame_id, msg.child_frame_id = 'odom', 'base_footprint'
    msg.header.stamp.sec = 10
    twist = msg.twist.twist

    def rejected(reason, now=10.):
        try:
            guard.braking_directions(safety, now)
        except ValueError as error:
            assert str(error) == reason
        else:
            raise AssertionError(reason)

    fault = 'wheel_feedback_outside_clearance_model'
    with patch.object(guard, 'count_publishers', return_value=1), patch.dict(guard.cfg):
        guard.on_wheel_odom(msg)
        for mapping, ignore in ((False, False), (True, False), (False, True), (True, True)):
            guard.cfg.update(mapping_zero_handoff=mapping, ignore_near_returns=ignore)
            for v, yaw in ((.212, 0.), (-.115, 0.), (.19, .51)):
                twist.linear.x, twist.angular.z = v, yaw
                if mapping and ignore:
                    assert guard.braking_directions(safety, 10.) == {1 if v > 0 else -1}
                else:
                    rejected(fault)
        for v, side, yaw in ((math.nan, 0., 0.), (.1, .1, 0.), (1.1, 0., 0.), (0., 0., 2.1)):
            twist.linear.x, twist.linear.y, twist.angular.z = v, side, yaw
            rejected(fault)
        rejected('wheel_feedback_stale', 11.)
    guard.wheel_odom = None


def run(directory):
    params = dict(estop_latch_path=str(Path(directory) / 'estop.json'),
                  emergency_kws_required=False, radar_required=True, scan_frame='mid360_scan',
                  mount_calibrated=True, geometry_confirmed=True, stopping_model_confirmed=True,
                  ignore_near_returns=True, ignore_scan_age=True, ignore_scan_timeout=True)
    guard = MotionGuard(parameter_overrides=[Parameter(key, value=value) for key, value in params.items()])
    pad = GamepadTeleop()
    robot = Node('scan_recovery_test')
    check_mapping_feedback(guard)
    executor = SingleThreadedExecutor()
    for node in (guard, pad, robot):
        executor.add_node(node)

    scan_pub = robot.create_publisher(LaserScan, '/scan', 1)
    external_pub = robot.create_publisher(TwistStamped, '/chassis/cmd_vel', 1)
    joy_pub = robot.create_publisher(Joy, '/joy', 1)
    state_pub = robot.create_publisher(String, '/robot/state', 1)
    runtime_calls, manual, final = [], [], []
    active = False
    scan_enabled = False
    request_enabled = False
    buttons = [0] * 11
    axes = [0.] * 8

    def set_mode(request, response):
        runtime_calls.append(request.mode)
        response.mode = request.mode
        response.success = True
        return response

    robot.create_service(SetRuntimeMode, '/robot/set_mode', set_mode)
    robot.create_subscription(TwistStamped, '/robot/cmd_vel', manual.append, 10)
    robot.create_subscription(Twist, '/cmd_vel', final.append, 10)

    def publish_inputs():
        now = robot.get_clock().now().to_msg()
        message = Joy(axes=axes, buttons=buttons)
        message.header.stamp = now
        joy_pub.publish(message)
        state_pub.publish(String(data=json.dumps(dict(
            mode='ROS_CONTROL' if active else 'IDLE', phase='ACTIVE' if active else 'IDLE',
            guard='lidar', module='NAVIGATION'))))
        if scan_enabled:
            increment = math.pi / 180
            scan = LaserScan(angle_min=-math.pi, angle_increment=increment,
                             angle_max=-math.pi + 359 * increment,
                             range_min=.1, range_max=8., ranges=[3.] * 360)
            scan.header.stamp, scan.header.frame_id = now, 'mid360_scan'
            scan_pub.publish(scan)
        if request_enabled:
            request = TwistStamped()
            request.header.stamp, request.header.frame_id = now, 'base_link'
            external_pub.publish(request)

    robot.create_timer(.05, publish_inputs)

    def spin_for(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=.02)

    try:
        guard.authority.fault('scan_timeout')
        spin_for(.7)
        buttons[4] = buttons[7] = 1   # LB + START while the scan is unavailable
        spin_for(.4)
        assert guard.authority.state == 'FAULT' and not runtime_calls
        scan_enabled = True
        spin_for(.6)
        assert guard.authority.state == 'FAULT' and not runtime_calls, 'Scan recovery is passive'

        buttons[7] = 0
        spin_for(.2)
        buttons[7] = 1
        spin_for(.35)
        assert guard.authority.state == 'DISARMED' and runtime_calls == ['ROS_CONTROL']
        assert manual and all(msg.twist.linear.x == 0. for msg in manual)

        axes[1] = 1.
        spin_for(.15)
        active = True
        spin_for(.35)
        assert all(msg.twist.linear.x == 0. for msg in manual), 'A deflected stick must not start the car on handover'
        axes[1] = 0.
        buttons[7] = 0  # LB remains held after successful recovery
        spin_for(.15)
        axes[1] = 1.
        spin_for(.35)
        assert any(msg.twist.linear.x > 0. for msg in manual)
        axes[1] = 0.
        assert final and all(msg.linear.x == msg.angular.z == 0. for msg in final)

        scan_enabled = False
        request_enabled = True
        guard.authority.select_mode('EXTERNAL')
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = 'base_link', 'mid360_scan'
        transform.transform.rotation.w = 1.
        guard.buffer.set_transform_static(transform, 'scan_recovery_test')
        spin_for(.4)
        assert guard.check()[0], guard.check()
        guard.cfg['ignore_scan_timeout'] = False
        assert guard.check()[1] == 'scan_timeout'
        guard.cfg['ignore_scan_timeout'] = True
        request_enabled = False
        spin_for(.3)
        assert guard.check()[1] == 'request_timeout'
        print('PASS: scan gap switch, retained command timeout, fresh LB+START, and neutral before drive')
    finally:
        executor.shutdown()
        for node in (robot, pad, guard):
            node.destroy_node()


if __name__ == '__main__':
    assert os.environ.get('ROS_DOMAIN_ID') == '188' and os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as directory:
            run(directory)
    finally:
        rclpy.shutdown()
