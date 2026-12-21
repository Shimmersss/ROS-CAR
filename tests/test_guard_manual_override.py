"""Isolated ROS test: the lidar guard skips scan checks only for marked gamepad commands."""
import tempfile
import time
from pathlib import Path
from unittest.mock import patch

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan

from motion_guard.node import MANUAL_FRAME, MotionGuard


def guard(directory, **extra):
    params = dict(estop_latch_path=str(Path(directory)/'estop.json'), emergency_kws_required=False,
                  radar_required=True, scan_frame='mid360_scan', mount_calibrated=True,
                  geometry_confirmed=True, stopping_model_confirmed=True, **extra)
    node = MotionGuard(parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    node.authority.select_mode('EXTERNAL')
    node.mode_since = 0.
    return node


def request(node, frame, v=.1):
    msg = TwistStamped()
    msg.header.frame_id, msg.header.stamp = frame, node.get_clock().now().to_msg()
    msg.twist.linear.x = v
    node.accept_request(msg, 'EXTERNAL')


def blocking_scan(node):
    scan = LaserScan()
    scan.header.frame_id, scan.header.stamp = 'mid360_scan', node.get_clock().now().to_msg()
    scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max = -3.14159, .0174533, .05, 30.
    scan.ranges = [.12]*360  # touching the body on every side
    node.on_scan(scan)


def main():
    rclpy.init()
    with tempfile.TemporaryDirectory() as directory:
        on = guard(directory, manual_override=True)
        with patch.object(on, 'count_publishers', side_effect=lambda topic: 0 if topic == '/scan' else 1):
            # No scan at all: a marked gamepad command still passes, a plain one does not.
            request(on, MANUAL_FRAME)
            assert on.check() == (True, 'manual_override', .1, 0.), on.check()
            request(on, 'base_link')
            assert on.check()[1] == 'missing_or_multiple_publishers:/scan', on.check()
        with patch.object(on, 'count_publishers', return_value=1):
            blocking_scan(on)
            request(on, MANUAL_FRAME, -.1)
            assert on.check() == (True, 'manual_override', -.1, 0.), on.check()
            # Speed limits and request age still apply to the gamepad.
            request(on, MANUAL_FRAME, 5.)
            assert on.check()[1] == 'invalid_velocity_request'
            request(on, MANUAL_FRAME)
            on.received['request'] = time.monotonic() - 10.
            assert on.check()[1] == 'request_timeout'
            on.authority.select_mode('FOLLOW')
            assert not on.check()[0]
        off = guard(directory)
        with patch.object(off, 'count_publishers', return_value=1):
            blocking_scan(off)
            request(off, MANUAL_FRAME)
            assert off.check()[1] == 'invalid_velocity_request', off.check()
        try:
            MotionGuard(parameter_overrides=[Parameter('manual_override', value=True),
                                             Parameter('estop_latch_path', value=str(Path(directory)/'e2.json'))])
        except ValueError as error:
            assert 'lidar guard' in str(error)
        else:
            raise AssertionError('manual_override without the lidar must be refused')
        on.destroy_node(); off.destroy_node()
    rclpy.shutdown()
    print('manual override guard test passed')


if __name__ == '__main__':
    main()
