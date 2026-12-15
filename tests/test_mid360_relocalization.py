"""Run the real small_gicp node with generated data in an isolated Humble domain."""

import os
from pathlib import Path
import random
import signal
import subprocess
from tempfile import TemporaryDirectory
import time

import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage


def main():
    rng = random.Random(33)
    points = [tuple(rng.uniform(-3., 3.) for _ in range(3)) for _ in range(900)]
    disjoint = [(x + 40., y, z) for x, y, z in points]
    rclpy.init()
    node = rclpy.create_node('mid360_registration_fixture')
    cloud = node.create_publisher(PointCloud2, '/pr33/cloud', 2)
    odom = node.create_publisher(Odometry, '/pr33/odom', 2)
    stamps = set()
    health, transforms = [], []
    node.create_subscription(Header, '/navigation/localization_health',
                             lambda msg: health.append(msg.stamp.sec), 10)
    node.create_subscription(TFMessage, '/tf', lambda msg: transforms.extend(
        tf for tf in msg.transforms if tf.header.frame_id == 'map' and tf.child_frame_id == 'odom'), 10)

    def drive(data, period, predicate=None):
        deadline = time.monotonic() + period
        while time.monotonic() < deadline:
            assert process.poll() is None, 'small_gicp exited'
            if data:
                cloud.publish(create_cloud_xyz32(Header(
                    frame_id='odom', stamp=node.get_clock().now().to_msg()), data))
            stamp = node.get_clock().now().to_msg()
            stamps.add((stamp.sec, stamp.nanosec))
            odom.publish(Odometry(header=Header(frame_id='odom', stamp=stamp),
                                  child_frame_id='base_footprint'))
            rclpy.spin_once(node, timeout_sec=.04)
            time.sleep(.03)
            if predicate and predicate():
                return
        if predicate:
            raise AssertionError('Expected registration state missing')

    try:
        with TemporaryDirectory(prefix='mid360-registration-') as temp:
            pcd = Path(temp) / 'map.pcd'
            pcd.write_text(
                'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                f'WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA ascii\n' +
                ''.join(f'{x} {y} {z}\n' for x, y, z in points))
            process = subprocess.Popen([
                'ros2', 'run', 'small_gicp_relocalization', 'small_gicp_relocalization_node',
                '--ros-args', '-p', f'prior_pcd_file:={pcd}', '-p', 'base_frame:=base_footprint',
                '-p', 'lidar_frame:=base_footprint', '-p', 'input_cloud_topic:=/pr33/cloud',
                '-p', 'correction_odom_topic:=/pr33/odom', '-p', 'max_iterations:=20', '-p', 'tracking_dist_sq:=0.0225',
                '-p', 'robot_base_frame:=base_footprint',
            ], start_new_session=True)
            try:
                drive(disjoint, 2.5)
                assert not transforms and not any(health), 'Initial guess became valid on failed scans'
                drive(points, 4., lambda: health and health[-1] > 0 and bool(transforms))
                drive(disjoint, 4., lambda: bool(health) and health[-1] == 0)
                assert not any(health[-1:]), 'Rejected scan kept prior localization valid'
                drive(disjoint, .45)  # Drain TF queued before the invalidation callback.
                count = len(transforms)
                drive(disjoint, 1.25)
                assert len(transforms) == count, 'Rejected scans republished an old transform'
                drive(points, 4., lambda: health and health[-1] > 0 and len(transforms) > count)
                drive(None, 4., lambda: health and health[-1] == 0)
                drive(None, .45)
                count = len(transforms)
                drive(None, .75)
                assert len(transforms) == count, 'Odom extended stale registration'
                times = [(tf.header.stamp.sec, tf.header.stamp.nanosec) for tf in transforms]
                assert set(times) <= stamps and times == sorted(set(times)), 'Wrong correction times'
                print('PASS small_gicp rejects invalid initial scans, invalidates on rejection and dropout, and recovers')
            finally:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                    try:
                        process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait(timeout=2)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
