"""Accumulate the odom-frame LIO cloud into a voxel map and save it as a binary PCD.

Only used in MID360 mapping mode, where map->odom is a fixed identity, so the saved
cloud and the SLAM Toolbox grid share the map frame. Saving never overwrites a file.
/navigation/save_map writes grid (PGM+YAML) and cloud (PCD) under map_dir with a timestamped name.
"""
import math
import os
import signal
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import Trigger
from .mid360_core import VoxelMap, grid_files, parse_pointcloud2_cdr, pcd_bytes

GRID_TIMEOUT_S = 10.  # SLAM Toolbox republishes /map every second


def write_new(path, blob):
    """Write atomically; FileExistsError instead of replacing a file created meanwhile."""
    tmp = path.with_name('.'+path.name+'.tmp')
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp.write_bytes(blob)
        os.link(tmp, path)
    finally:
        tmp.unlink(missing_ok=True)


def save_bundle(base, blobs):
    """Write base.<suffix> for every (suffix, bytes); a failure leaves none of them behind."""
    paths = [base.with_name(base.name+'.'+suffix) for suffix, _ in blobs]
    for path in paths:
        if path.exists():
            raise FileExistsError(path)
    written = []
    try:
        for path, (_, blob) in zip(paths, blobs):
            write_new(path, blob)
            written.append(path)
    except OSError:
        for path in written:
            path.unlink(missing_ok=True)
        raise


class CloudMapRecorder(Node):
    def __init__(self, **kwargs):
        super().__init__('cloud_map_recorder', **kwargs)
        for key, value in dict(odom_frame='odom', leaf_m=.1, max_voxels=3_000_000,
                               map_dir='~/ROSCAR-maps').items():
            self.declare_parameter(key, value, ParameterDescriptor(read_only=True))
        # Set by save_navigation_map.sh right before calling the save service.
        self.declare_parameter('output_path', '')
        self.map = VoxelMap(self.get_parameter('leaf_m').value, self.get_parameter('max_voxels').value)
        self.create_subscription(PointCloud2, '/navigation/lio_cloud', self.on_cloud, 2, raw=True)
        self.grid, self.grid_at = None, -math.inf
        self.create_subscription(OccupancyGrid, '/map', self.on_grid, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_service(Trigger, '/navigation/save_cloud_map', self.save)
        self.create_service(Trigger, '/navigation/save_map', self.save_map)

    def on_cloud(self, raw):
        try:
            _, frame, pts, _ = parse_pointcloud2_cdr(raw)
        except ValueError:
            return
        if frame == self.get_parameter('odom_frame').value:
            self.map.add(pts)

    def on_grid(self, message):
        self.grid, self.grid_at = message, time.monotonic()

    def save_map(self, request, response):
        response.success = False
        grid = self.grid
        if grid is None or time.monotonic()-self.grid_at > GRID_TIMEOUT_S:
            response.message = 'No current /map'
            return response
        if not len(self.map):
            response.message = 'No LIO cloud recorded yet'
            return response
        base = (Path(self.get_parameter('map_dir').value).expanduser()
                / time.strftime('map_%Y%m%d_%H%M%S')).absolute()
        info, q = grid.info, grid.info.origin.orientation
        yaw = math.atan2(2.*(q.w*q.z+q.x*q.y), 1.-2.*(q.y*q.y+q.z*q.z))
        try:
            pgm, yaml = grid_files(info.width, info.height, info.resolution,
                                   (info.origin.position.x, info.origin.position.y, yaw),
                                   grid.data, base.name+'.pgm')
            save_bundle(base, [('pcd', pcd_bytes(self.map.points())), ('pgm', pgm), ('yaml', yaml)])
        except (OSError, ValueError) as exc:
            response.message = 'Save failed: %s' % exc
            return response
        response.success = True
        response.message = '%s.yaml/pgm/pcd (%d x %d, %d points)' % (base, info.width, info.height, len(self.map))
        return response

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
        try:
            write_new(path, pcd_bytes(self.map.points()))
        except OSError as exc:
            response.message = 'Save failed: %s' % exc
            return response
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
