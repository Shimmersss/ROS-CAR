"""Publish Webots sensor samples as the topics consumed by the existing MID360 stack."""
import base64
import struct

import numpy as np
from builtin_interfaces.msg import Time
from livox_ros_driver2.msg import CustomMsg
from sensor_msgs.msg import Imu, PointCloud2, PointField
from rclpy.qos import qos_profile_sensor_data

LIVOX_POINT = np.dtype({
    'names': ['xyz', 'reflectivity'],
    'formats': [('<f4', 3), 'u1'],
    'offsets': [4, 16],
    'itemsize': 20,
})
STAMPED_POINT = np.dtype({
    'names': ['xyz', 'stamp'],
    'formats': [('<f4', 3), '<f8'],
    'offsets': [0, 16],
    'itemsize': 24,
})


def ros_stamp(t):
    sec, nsec = divmod(round(t * 1e9), 10**9)
    return Time(sec=sec, nanosec=nsec)


def livox_cdr(stamp, xyz):
    points = np.zeros(len(xyz), dtype=LIVOX_POINT)
    points['xyz'] = xyz
    points['reflectivity'] = 100
    header = struct.pack('<4BiiI7s5xQIB3xI', 0, 1, 0, 0, stamp.sec, stamp.nanosec, 7,
                         b'mid360\0', stamp.sec*10**9 + stamp.nanosec, len(points), 0, len(points))
    # One exposure for the fixed Webots depth renderer, so every intra-frame offset is zero.
    return header + points.tobytes()[:-1]


class Sensors:
    def __init__(self, node):
        self.imu_pub = node.create_publisher(Imu, '/livox/imu', qos_profile_sensor_data)
        self.lidar_pub = node.create_publisher(CustomMsg, '/livox/lidar', qos_profile_sensor_data)
        self.cloud_pub = node.create_publisher(PointCloud2, '/livox/lidar/pointcloud', qos_profile_sensor_data)
        self.fields = [PointField(name=key, offset=i*4, datatype=PointField.FLOAT32, count=1)
                       for i, key in enumerate('xyz')]
        self.fields.append(PointField(name='timestamp', offset=16, datatype=PointField.FLOAT64, count=1))
        self.count = 0

    def publish(self, t, imu, scan):
        for tm, ax, ay, az, gx, gy, gz in imu:
            message = Imu()
            message.header.stamp = ros_stamp(tm)
            message.header.frame_id = 'mid360_imu'
            message.orientation_covariance[0] = -1.
            message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z = ax, ay, az
            message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z = gx, gy, gz
            self.imu_pub.publish(message)
        if not scan:
            return
        xyz = np.frombuffer(base64.b64decode(scan, validate=True), dtype='<f4').reshape(-1, 3)
        if len(xyz) < 150:
            return
        stamp = ros_stamp(t)
        self.lidar_pub.publish(livox_cdr(stamp, xyz))
        points = np.zeros(len(xyz), dtype=STAMPED_POINT)
        points['xyz'] = xyz
        points['stamp'] = stamp.sec*10**9 + stamp.nanosec
        message = PointCloud2(height=1, width=len(points), fields=self.fields, point_step=24,
                              row_step=24*len(points), is_dense=True)
        message.header.stamp = stamp
        message.header.frame_id = 'mid360'
        message.data = points.tobytes()
        self.cloud_pub.publish(message)
        self.count += 1
        if self.count % 100 == 1:
            print(f'MID360 scans sent: {self.count}, current cloud {len(xyz)} 3-D returns', flush=True)
