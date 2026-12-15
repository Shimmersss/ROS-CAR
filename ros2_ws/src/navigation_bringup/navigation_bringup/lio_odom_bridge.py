"""Point-LIO -> planar odom->base_footprint TF, odometry and an odom-frame cloud.

Sole owner of odom->base_footprint in the MID360 chain. Device stamps are mapped to
host time through the MID360 IMU stream; while that mapping or the LIO pose is invalid
nothing is published, so TF and odometry consumers time out and stop.
"""
import json
import math
import signal
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from .mid360_core import (DeviceClock, MountConfig, OdomAnchor, parse_pointcloud2_cdr,
                          pointcloud2_xyz_cdr, pose_to_transform, stamp_from_seconds)


def seconds(stamp):
    return stamp.sec+stamp.nanosec*1e-9


class LioOdomBridge(Node):
    def __init__(self, **kwargs):
        super().__init__('mid360_lio_bridge', **kwargs)
        defaults = dict(mount_confirmed=False, mount_xyz=[0., 0., 0.], mount_rpy=[0., 0., 0.],
                        imu_in_lidar=[.011, .02329, -.04412], odom_frame='odom', base_frame='base_footprint',
                        lio_world_frame='camera_init', odometry_topic='/aft_mapped_to_init',
                        cloud_topic='/cloud_registered', clock_topic='/livox/lidar/pointcloud', time_field='timestamp',
                        max_tf_rate_hz=50., max_height_m=.15, max_tilt_deg=6., max_speed_mps=1.5,
                        max_yaw_rate_rps=3., max_latency_s=.25, cloud_rate_hz=5., check_pose_jump=True)
        for key, value in defaults.items():
            self.declare_parameter(key, value, ParameterDescriptor(read_only=True))
        c = self.cfg = {k: self.get_parameter(k).value for k in defaults}
        mount = MountConfig(dict(confirmed=c['mount_confirmed'], xyz=list(c['mount_xyz']),
                                 rpy=list(c['mount_rpy']), imu_in_lidar=list(c['imu_in_lidar'])))
        for key in ('max_tf_rate_hz', 'cloud_rate_hz', 'max_height_m', 'max_tilt_deg', 'max_speed_mps',
                    'max_yaw_rate_rps', 'max_latency_s'):
            if not math.isfinite(c[key]) or c[key] <= 0:
                raise ValueError(key+' must be positive and finite')
        self.anchor = OdomAnchor(mount, c['max_height_m'], math.radians(c['max_tilt_deg']),
                                 c['max_speed_mps'], c['max_yaw_rate_rps'], check_pose_jump=c['check_pose_jump'])
        self.clock = DeviceClock(max_latency_s=c['max_latency_s'], settle_samples=10)
        self.tf = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/navigation/lio_odom', 10)
        self.cloud_pub = self.create_publisher(PointCloud2, '/navigation/lio_cloud', 2)
        self.state_pub = self.create_publisher(String, '/navigation/lio_state', 10)
        # Device clock from the raw MID360 frames (10 Hz): per-point times give the frame end.
        self.create_subscription(PointCloud2, c['clock_topic'], self.on_clock, qos_profile_sensor_data, raw=True)
        self.create_subscription(Odometry, c['odometry_topic'], self.on_odometry, 20)
        self.create_subscription(PointCloud2, c['cloud_topic'], self.on_cloud, 2, raw=True)
        self.last_tf = -math.inf
        self.last_cloud = -math.inf
        self.prev = None
        self.twist = (0., 0.)
        self.published_at = -math.inf
        self.reason = 'waiting_for_lio'
        self.create_timer(.5, self.report)

    def host_now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def on_clock(self, raw):
        try:
            _, _, _, end = parse_pointcloud2_cdr(raw, self.cfg['time_field'], want_xyz=False)
        except ValueError:
            self.clock.reset()
            return
        if end is None or not self.clock.update(end, self.host_now()):
            self.reason = 'device_clock_settling'

    def on_odometry(self, msg):
        c = self.cfg
        if msg.header.frame_id != c['lio_world_frame']:
            self.reason = 'unexpected_lio_frame'
            return
        stamp = self.clock.to_host(seconds(msg.header.stamp))
        if stamp is None:
            self.reason = 'device_clock_invalid'
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        try:
            world_imu = pose_to_transform((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        except ValueError:
            self.reason = 'invalid_lio_pose'
            return
        previous_fault = self.anchor.fault
        pose = self.anchor.update(stamp, world_imu)
        if not previous_fault and self.anchor.fault_pose is not None:
            self.get_logger().error('lio_nonplanar_pose ' + json.dumps(self.anchor.fault_pose))
        if pose is None:
            self.reason = self.anchor.fault or 'stale_lio_sample'
            return
        if stamp-self.last_tf < 1./c['max_tf_rate_hz']:
            return
        self.last_tf = stamp
        x, y, yaw = pose
        if self.prev is not None:
            dt = stamp-self.prev[0]
            if 0 < dt < .5:
                dx, dy = x-self.prev[1], y-self.prev[2]
                v = (dx*math.cos(yaw)+dy*math.sin(yaw))/dt
                w = math.atan2(math.sin(yaw-self.prev[3]), math.cos(yaw-self.prev[3]))/dt
                self.twist = (.5*self.twist[0]+.5*v, .5*self.twist[1]+.5*w)
            else:
                self.twist = (0., 0.)
        self.prev = (stamp, x, y, yaw)
        sec, nsec = stamp_from_seconds(stamp)
        t = TransformStamped()
        t.header.stamp.sec, t.header.stamp.nanosec = sec, nsec
        t.header.frame_id, t.child_frame_id = c['odom_frame'], c['base_frame']
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw/2), math.cos(yaw/2)
        self.tf.sendTransform(t)
        o = Odometry()
        o.header = t.header
        o.child_frame_id = c['base_frame']
        o.pose.pose.position.x, o.pose.pose.position.y = x, y
        o.pose.pose.orientation = t.transform.rotation
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.twist
        self.odom_pub.publish(o)
        self.published_at = time.monotonic()
        self.reason = 'ok'

    def on_cloud(self, raw):
        try:
            device, frame, world, _ = parse_pointcloud2_cdr(raw)
        except ValueError:
            return
        if frame != self.cfg['lio_world_frame']:
            return
        stamp = self.clock.to_host(device)
        if stamp is None or stamp-self.last_cloud < 1./self.cfg['cloud_rate_hz']:
            return
        pts = self.anchor.odom_points(world)
        if pts is None:
            return
        self.last_cloud = stamp
        # Serialized directly: building a PointCloud2 object per frame is the costly part.
        self.cloud_pub.publish(pointcloud2_xyz_cdr(stamp, self.cfg['odom_frame'], pts))

    def report(self):
        age = time.monotonic()-self.published_at
        self.state_pub.publish(String(data=json.dumps(dict(
            ok=self.reason == 'ok' and age < .5, reason=self.reason, fault=self.anchor.fault,
            fault_pose=self.anchor.fault_pose, clock_valid=self.clock.valid(), odom_age_s=None if not math.isfinite(age) else round(age, 3)))))


def main(args=None):
    def terminate(signum, frame):
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, terminate)
    signal.signal(signal.SIGTERM, terminate)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = LioOdomBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
