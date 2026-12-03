"""Raw MID360 point cloud -> level LaserScan in mid360_scan for costmaps and motion_guard.

Uses only the static mount, never LIO poses. Bins without a return inside the height
band are +inf. MID360 sees nothing below about -7 deg, so low obstacles close to the
vehicle can be missing; motion_guard accepts +inf bins only with allow_infinite_clear.
"""
import math
import signal
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import LaserScan, PointCloud2
from .mid360_core import DeviceClock, MountConfig, parse_pointcloud2_cdr, scan_ranges, stamp_from_seconds


class Mid360Scan(Node):
    def __init__(self, **kwargs):
        super().__init__('mid360_scan', **kwargs)
        defaults = dict(mount_confirmed=False, mount_xyz=[0., 0., 0.], mount_rpy=[0., 0., 0.],
                        lidar_frame='mid360', scan_frame='mid360_scan', cloud_topic='/livox/lidar/pointcloud',
                        time_field='timestamp', scan_topic='/scan', angle_increment_deg=1.,
                        range_min=.1, range_max=10., min_height_m=.08, max_height_m=1.2,
                        body_length_m=.5, body_width_m=.4, body_padding_m=.03, max_latency_s=.25)
        for key, value in defaults.items():
            self.declare_parameter(key, value, ParameterDescriptor(read_only=True))
        c = self.cfg = {k: self.get_parameter(k).value for k in defaults}
        self.mount = MountConfig(dict(confirmed=c['mount_confirmed'], xyz=list(c['mount_xyz']),
                                      rpy=list(c['mount_rpy'])))
        if not 0 < c['angle_increment_deg'] <= 2:
            raise ValueError('angle_increment_deg must be within (0, 2] for motion_guard')
        self.increment = math.radians(c['angle_increment_deg'])
        scan_ranges([], self.mount, self.increment, c['range_min'], c['range_max'], c['min_height_m'],
                    c['max_height_m'], (c['body_length_m'], c['body_width_m']), c['body_padding_m'])
        self.clock = DeviceClock(max_latency_s=c['max_latency_s'], settle_samples=10)
        self.pub = self.create_publisher(LaserScan, c['scan_topic'], qos_profile_sensor_data)
        # Raw CDR: rclpy object conversion of ~0.5 MB clouds costs far more CPU than the scan math.
        self.create_subscription(PointCloud2, c['cloud_topic'], self.on_cloud, qos_profile_sensor_data, raw=True)
        self.last_stamp = None

    def on_cloud(self, raw):
        c = self.cfg
        try:
            device, frame, pts, end = parse_pointcloud2_cdr(raw, c['time_field'])
        except ValueError:
            self.clock.reset()
            return
        if frame != c['lidar_frame'] or end is None:
            return
        # Device clock from the frame end (last point) against arrival: transport latency only.
        self.clock.update(end, self.get_clock().now().nanoseconds*1e-9)
        stamp = self.clock.to_host(device)
        if stamp is None or (self.last_stamp is not None and stamp <= self.last_stamp):
            return
        amin, amax, ranges = scan_ranges(pts, self.mount, self.increment, c['range_min'], c['range_max'],
                                         c['min_height_m'], c['max_height_m'],
                                         (c['body_length_m'], c['body_width_m']), c['body_padding_m'])
        scan = LaserScan()
        scan.header.stamp.sec, scan.header.stamp.nanosec = stamp_from_seconds(stamp)
        scan.header.frame_id = c['scan_frame']
        scan.angle_min, scan.angle_max, scan.angle_increment = amin, amax, self.increment
        scan.scan_time = 0. if self.last_stamp is None else max(0., stamp-self.last_stamp)
        scan.range_min, scan.range_max = float(c['range_min']), float(c['range_max'])
        scan.ranges = ranges.astype(float).tolist()
        self.last_stamp = stamp
        self.pub.publish(scan)


def main(args=None):
    def terminate(signum, frame):
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, terminate)
    signal.signal(signal.SIGTERM, terminate)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Mid360Scan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
