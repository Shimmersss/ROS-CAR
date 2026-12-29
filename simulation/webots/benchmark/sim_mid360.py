"""Read real Webots depth returns and IMU packets in the simulated MID360 frame."""
import ctypes
import math

import numpy as np
from controller.wb import wb

BASIC_MS = 8
SCAN_MS = 96
POINT = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('layer', '<i4'), ('time', '<f4')])


class Mid360:
    def __init__(self, robot):
        self.lidar = robot.getDevice('sim_mid360')
        self.accel = robot.getDevice('sim_mid360_accel')
        self.gyro = robot.getDevice('sim_mid360_gyro')
        self.lidar.enable(SCAN_MS)
        self.lidar.enablePointCloud()
        self.accel.enable(BASIC_MS)
        self.gyro.enable(BASIC_MS)
        self.point_count = self.lidar.getHorizontalResolution() * self.lidar.getNumberOfLayers()
        self.rng = np.random.default_rng(360)

    def imu(self):
        # Webots proper acceleration is in m/s². The Livox ROS driver reports g.
        return [*(value / 9.81 for value in self.accel.getValues()), *self.gyro.getValues()]

    def scan(self):
        pointer = wb.wb_lidar_get_point_cloud(self.lidar._tag)
        native = ctypes.string_at(pointer, self.point_count * POINT.itemsize)
        data = np.frombuffer(native, dtype=POINT)
        xyz = np.column_stack([data[key] for key in 'xyz'])
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        horizontal = np.hypot(xyz[:, 0], xyz[:, 1])
        elevation = np.arctan2(xyz[:, 2], horizontal)
        radius = np.hypot(horizontal, xyz[:, 2])
        keep = ((elevation >= math.radians(-7)) & (elevation <= math.radians(52))
                & (radius >= .30))
        xyz = xyz[keep]
        if len(xyz) > 8000:
            xyz = xyz[self.rng.choice(len(xyz), size=8000, replace=False)]
        return np.ascontiguousarray(xyz, dtype='<f4')
