"""Isolated Humble integration test. Supply a copied recorder YAML, never a live domain."""
import os
from pathlib import Path
import shutil
import sys
import tempfile
import time

import numpy as np
import rclpy
from nav2_msgs.srv import LoadMap
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import Trigger

from navigation_bringup.cloud_map_recorder import CloudMapRecorder
from navigation_bringup.mapping_resume import checkpoint, rotation
from navigation_bringup.mid360_core import pointcloud2_xyz_cdr


def check(root, source):
    for ext in ('.yaml', '.pgm', '.pcd'):
        shutil.copy(source.with_suffix(ext), root)
    world, _ = checkpoint(root, source.stem)
    points = world[0]
    scan = points[np.linalg.norm(points[:, :2], axis=1) < 6][::4].copy()
    scan[:, :2] = scan[:, :2] @ rotation(np.pi/2) + [1., -1.]
    node = CloudMapRecorder(parameter_overrides=[Parameter('map_dir', value=str(root))])
    client = rclpy.create_node('resume_test')
    grid = client.create_publisher(OccupancyGrid, '/map', QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    cloud = client.create_publisher(PointCloud2, '/navigation/lio_cloud', 2)
    odom = client.create_publisher(Odometry, '/navigation/lio_odom', 1)
    preview = []
    client.create_subscription(OccupancyGrid, '/mapping/merged_map', preview.append, 1)
    resume = client.create_client(LoadMap, '/navigation/resume_mapping')
    save = client.create_client(Trigger, '/navigation/save_map')

    def wait(condition):
        until = time.monotonic()+12
        while not condition():
            assert time.monotonic() < until, 'ROS timeout'
            for n in (node, client):
                rclpy.spin_once(n, timeout_sec=.005)

    def call(service, req):
        future = service.call_async(req)
        wait(future.done)
        return future.result()

    wait(lambda: all(pub.get_subscription_count() for pub in (grid, cloud, odom)) and
         resume.service_is_ready() and save.service_is_ready() and node.preview.get_subscription_count())
    req = LoadMap.Request(map_url=source.stem)
    assert call(resume, req).result != 0
    g = OccupancyGrid()
    g.header.frame_id = 'map'
    g.info.resolution = .05
    g.info.width = g.info.height = 2
    g.info.origin.position.x = 16.
    g.data = [0, 100, 0, -1]
    grid.publish(g)
    wait(lambda: node.grid is not None)
    t = time.time()
    for i, pts in enumerate(np.array_split(scan, 8)):
        cloud.publish(pointcloud2_xyz_cdr(t-(7-i)*.2, 'odom', pts))
        wait(lambda: len(node.recent) == i+1)
    msg = Odometry()
    msg.header.frame_id = 'odom'
    msg.header.stamp = client.get_clock().now().to_msg()
    msg.pose.pose.position.x, msg.pose.pose.position.y = 1., -1.
    odom.publish(msg)
    wait(lambda: node.position is not None)
    count = len(node.map)
    assert call(resume, LoadMap.Request(map_url='../invalid')).result != 0
    assert node.prior is None and len(node.map) == count
    result = call(resume, req)
    assert result.result == 0 and len(node.map) > count
    wait(lambda: preview)
    assert preview[-1].data == result.map.data
    assert np.allclose(node.prior.rot, rotation(np.pi/2), atol=.03)
    assert np.allclose(node.prior.offset, [1, -1], atol=.08)
    assert call(resume, req).result != 0
    g.info.origin.position.x = 18.
    grid.publish(g)
    wait(lambda: len(preview) >= 2)
    assert preview[-1].info.width > result.map.info.width
    saved = call(save, Trigger.Request())
    assert saved.success, saved.message
    out, cells = checkpoint(root, next(p.stem for p in root.glob('*.yaml') if p.stem != source.stem))
    assert cells.shape == (preview[-1].info.height, preview[-1].info.width)
    assert cells.ravel().tolist() == list(preview[-1].data)
    assert len(out[0]) == len(node.map)
    for ext in ('.yaml', '.pgm', '.pcd'):
        original = source.with_suffix(ext)
        assert original.read_bytes() == (root/original.name).read_bytes()
    print('PASS', node.prior.score, node.prior.offset, saved.message)
    client.destroy_node()
    node.destroy_node()


if __name__ == '__main__':
    assert os.environ.get('ROS_DOMAIN_ID') == '191' and os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    rclpy.init()
    with tempfile.TemporaryDirectory() as tmp:
        check(Path(tmp), Path(sys.argv[1]))
    rclpy.shutdown()
