"""Convert rectified Gemini depth into marking-only Nav2 obstacles."""

import math
import signal

import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField


def depth_points(image, info):
    encodings = {'16UC1': ('u2', .001), '32FC1': ('f4', 1.)}
    if image.encoding not in encodings or (image.width, image.height) != (info.width, info.height):
        raise ValueError('Invalid depth encoding or image size')
    sample_type, scale = encodings[image.encoding]
    dtype = np.dtype(('>' if image.is_bigendian else '<') + sample_type)
    if (image.width <= 0 or image.height <= 0 or image.step < image.width * dtype.itemsize
            or len(image.data) != image.height * image.step):
        raise ValueError('Invalid depth image layout')
    fx, fy, cx, cy = info.p[0], info.p[5], info.p[2], info.p[6]
    if not all(map(math.isfinite, (fx, fy, cx, cy))) or fx <= 0 or fy <= 0:
        raise ValueError('Invalid rectified intrinsics')
    depth = np.ndarray((image.height, image.width), dtype=dtype, buffer=bytes(image.data),
                       strides=(image.step, dtype.itemsize))
    sampled = depth[::2, ::2]
    rows, cols = np.nonzero(np.isfinite(sampled) & (sampled >= .10 / scale) & (sampled <= 2.5 / scale))
    z = sampled[rows, cols] * scale
    rows, cols = 2 * rows, 2 * cols
    return np.asarray(np.column_stack(((cols - cx) * z / fx, (rows - cy) * z / fy, z)), dtype='<f4')


class DepthObstacles(Node):
    def __init__(self):
        super().__init__('navigation_depth_obstacles')
        self.frame = self.declare_parameter('optical_frame', 'camera_color_optical_frame',
                                            ParameterDescriptor(read_only=True)).value
        self.images = {}
        self.infos = {}
        self.latest_stamp = 0
        self.pub = self.create_publisher(PointCloud2, '/navigation/depth_obstacles', qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw',
                                 self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/color/camera_info_rect',
                                 self.on_info, qos_profile_sensor_data)

    def on_image(self, msg):
        self.on_message(msg, self.images, self.infos, is_image=True)

    def on_info(self, msg):
        self.on_message(msg, self.infos, self.images, is_image=False)

    def on_message(self, msg, cache, other, *, is_image):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        now = self.get_clock().now().nanoseconds
        if (msg.header.frame_id != self.frame or stamp <= 0 or not 0 <= now - stamp <= 250_000_000
                or (is_image and stamp <= self.latest_stamp)):
            return
        cache[stamp] = msg
        for old in sorted(cache)[:-4]:
            del cache[old]
        if stamp not in cache or not other:
            return
        # Registration keeps the depth exposure's timestamp and publishes the
        # intrinsics with the color timestamp. Its synchronization slop is 60 ms.
        matching = min(other, key=lambda candidate: abs(candidate - stamp))
        if abs(matching - stamp) > 60_000_000 or not 0 <= now - matching <= 250_000_000:
            return
        image_stamp, info_stamp = (stamp, matching) if is_image else (matching, stamp)
        image, info = self.images.pop(image_stamp), self.infos.pop(info_stamp)
        if image_stamp <= self.latest_stamp:
            return
        try:
            points = depth_points(image, info)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=2.)
            return
        if not len(points):
            return
        self.latest_stamp = image_stamp
        fields = [PointField(name=axis, offset=offset, datatype=PointField.FLOAT32, count=1)
                  for axis, offset in zip('xyz', (0, 4, 8))]
        self.pub.publish(PointCloud2(header=image.header, height=1, width=len(points), fields=fields,
                                    is_dense=True, point_step=12, row_step=12 * len(points),
                                    data=points.tobytes()))


def main():
    def terminate(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = DepthObstacles()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
