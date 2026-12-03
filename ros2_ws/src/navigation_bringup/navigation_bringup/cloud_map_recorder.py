"""Accumulate the odom-frame LIO cloud into a voxel map and save it as a binary PCD.

Only used in MID360 mapping mode, where map->odom is a fixed identity, so the saved
cloud and the SLAM Toolbox grid share the map frame. Saving never overwrites a file.
"""
import os
import signal
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import Trigger
from .mid360_core import VoxelMap, parse_pointcloud2_cdr, pcd_bytes


class CloudMapRecorder(Node):
    def __init__(self, **kwargs):
        super().__init__('cloud_map_recorder', **kwargs)
        for key, value in dict(odom_frame='odom', leaf_m=.1, max_voxels=3_000_000).items():
            self.declare_parameter(key, value, ParameterDescriptor(read_only=True))
        # Set by save_navigation_map.sh right before calling the save service.
        self.declare_parameter('output_path', '')
        self.map = VoxelMap(self.get_parameter('leaf_m').value, self.get_parameter('max_voxels').value)
        self.create_subscription(PointCloud2, '/navigation/lio_cloud', self.on_cloud, 2, raw=True)
        self.create_service(Trigger, '/navigation/save_cloud_map', self.save)

    def on_cloud(self, raw):
        try:
            _, frame, pts, _ = parse_pointcloud2_cdr(raw)
        except ValueError:
            return
        if frame == self.get_parameter('odom_frame').value:
            self.map.add(pts)

    def save(self, request, response):
        raw = self.get_parameter('output_path').value
        response.success = False
        if not raw or not raw.endswith('.pcd'):
            response.message = 'Set output_path to an absolute .pcd path first'
            return response
        path = Path(raw).expanduser()
        if not path.is_absolute() or path.exists():
            response.message = 'output_path must be absolute and must not exist'
            return response
        if not len(self.map):
            response.message = 'No LIO cloud recorded yet'
            return response
        tmp = path.with_name('.'+path.name+'.tmp')
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            tmp.write_bytes(pcd_bytes(self.map.points()))
            os.link(tmp, path)  # fails instead of replacing a file created meanwhile
        except OSError as exc:
            response.message = 'Save failed: %s' % exc
            return response
        finally:
            tmp.unlink(missing_ok=True)
        response.success, response.message = True, '%s (%d points)' % (path, len(self.map))
        return response


def main(args=None):
    def terminate(signum, frame):
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, terminate)
    signal.signal(signal.SIGTERM, terminate)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = CloudMapRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
