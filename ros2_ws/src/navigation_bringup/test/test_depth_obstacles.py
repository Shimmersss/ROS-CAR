"""Project aligned Gemini depth in its optical frame and preserve the depth timestamp."""

import unittest

import numpy as np
import rclpy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header

from navigation_bringup.depth_obstacles import DepthObstacles, depth_points


def inputs():
    depths = np.array([[0, 0, 1200, 0], [0, 0, 0, 0], [400, 0, 9000, 0]], dtype='>u2')
    image = Image(width=4, height=3, step=8, encoding='16UC1', is_bigendian=1, data=depths.tobytes())
    info = CameraInfo(width=4, height=3, p=[2., 0., 0., 0., 0., 2., 0., 0., 0., 0., 1., 0.])
    return image, info


class DepthObstaclesTest(unittest.TestCase):
    def test_filters_missing_and_out_of_range_depth(self):
        image, info = inputs()
        np.testing.assert_allclose(depth_points(image, info), [[1.2, 0., 1.2], [0., .4, .4]])

    def test_rejects_incompatible_calibration(self):
        image, info = inputs()
        info.width = 2
        with self.assertRaises(ValueError):
            depth_points(image, info)

    def test_distinct_color_and_depth_exposures_are_paired(self):
        from unittest.mock import Mock
        rclpy.init()
        node = DepthObstacles()
        try:
            node.pub = Mock()
            image, info = inputs()
            now = node.get_clock().now().nanoseconds
            frame = 'camera_color_optical_frame'
            image.header = Header(frame_id=frame, stamp=Time(nanoseconds=now - 20_000_000).to_msg())
            info.header = Header(frame_id=frame, stamp=Time(nanoseconds=now - 40_000_000).to_msg())
            node.on_info(info)
            node.on_image(image)
            msg = node.pub.publish.call_args.args[0]
            self.assertEqual(msg.header, image.header)
            self.assertEqual(msg.width, 2)
        finally:
            node.destroy_node()
            rclpy.shutdown()
