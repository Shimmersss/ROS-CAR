#!/usr/bin/env python3
"""Read-only MID360 chain check: topic rates, LIO bridge state, drift and scan coverage.

Run in the same ROS domain as mid360_sensor.launch.py while the vehicle stands still.
Publishes nothing. A pass here is a stationary software check, not a navigation test.
"""
import argparse
import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from std_msgs.msg import String


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=30.)
    args = ap.parse_args()
    rclpy.init()
    n = Node('mid360_static_check')
    counts, first, last, state = {}, {}, {}, {}
    host = lambda: n.get_clock().now().nanoseconds*1e-9
    ages = []

    def track(name):
        def cb(msg):
            counts[name] = counts.get(name, 0)+1
            if name == 'odom':
                p = msg.pose.pose.position
                q = msg.pose.pose.orientation
                pose = (p.x, p.y, math.atan2(2*q.w*q.z, 1-2*q.z*q.z))
                first.setdefault(name, pose)
                last[name] = pose
            if name == 'scan':
                finite = sum(1 for r in msg.ranges if math.isfinite(r))
                last['scan'] = (len(msg.ranges), finite, min((r for r in msg.ranges if math.isfinite(r)), default=None))
            if hasattr(msg, 'header'):
                ages.append((name, host()-(msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)))
        return cb
    n.create_subscription(Imu, '/livox/imu', track('imu'), qos_profile_sensor_data)
    n.create_subscription(PointCloud2, '/livox/lidar/pointcloud', track('cloud'), qos_profile_sensor_data)
    n.create_subscription(Odometry, '/aft_mapped_to_init', track('lio'), 20)
    n.create_subscription(Odometry, '/navigation/lio_odom', track('odom'), 20)
    n.create_subscription(PointCloud2, '/navigation/lio_cloud', track('odom_cloud'), 2)
    n.create_subscription(LaserScan, '/scan', track('scan'), qos_profile_sensor_data)
    n.create_subscription(String, '/navigation/lio_state', lambda m: state.update(json.loads(m.data)), 10)
    start = time.monotonic()
    while time.monotonic()-start < args.seconds:
        rclpy.spin_once(n, timeout_sec=.05)
    dur = time.monotonic()-start
    report = {k: round(v/dur, 1) for k, v in counts.items()}
    lat = {}
    for name, age in ages:
        lat.setdefault(name, []).append(age)
    report_age = {k: dict(median=round(sorted(v)[len(v)//2], 4), max=round(max(v), 4)) for k, v in lat.items()}
    drift = None
    if 'odom' in first:
        (x0, y0, a0), (x1, y1, a1) = first['odom'], last['odom']
        drift = dict(xy_m=round(math.hypot(x1-x0, y1-y0), 4), yaw_deg=round(math.degrees(
            math.atan2(math.sin(a1-a0), math.cos(a1-a0))), 3), last=[round(v, 4) for v in last['odom']])
    print(json.dumps(dict(seconds=round(dur, 1), rate_hz=report, stamp_age_s=report_age, bridge=state,
                          drift=drift, scan=last.get('scan')), ensure_ascii=False, indent=1))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
