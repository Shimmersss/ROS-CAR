"""Accumulate the odom-frame LIO cloud into a voxel map and save it as a binary PCD.

Only used in MID360 mapping mode, where map->odom is a fixed identity, so the saved
cloud and the SLAM Toolbox grid share the map frame. Saving never overwrites a file.
/navigation/save_map writes grid (PGM+YAML) and cloud (PCD) under map_dir with a timestamped name.
"""
from collections import deque
from copy import deepcopy
import math
import os
import signal
import time
from pathlib import Path
import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.srv import LoadMap
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import Trigger
from .mid360_core import VoxelMap, grid_files, parse_pointcloud2_cdr, pcd_bytes
from .mapping_resume import Prior, checkpoint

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
        self.recent = deque(maxlen=8)
        self.position = self.prior = self.local_grid = None
        self.create_subscription(Odometry, '/navigation/lio_odom', self.on_odom, 2)
        self.preview = self.create_publisher(OccupancyGrid, '/mapping/merged_map', 1)
        self.create_service(LoadMap, '/navigation/resume_mapping', self.resume)
        self.create_subscription(PointCloud2, '/navigation/lio_cloud', self.on_cloud, 2, raw=True)
        self.grid, self.grid_at = None, -math.inf
        self.create_subscription(OccupancyGrid, '/map', self.on_grid, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_service(Trigger, '/navigation/save_cloud_map', self.save)
        self.create_service(Trigger, '/navigation/save_map', self.save_map)

    def on_cloud(self, raw):
        try:
            stamp, frame, pts, _ = parse_pointcloud2_cdr(raw)
        except ValueError:
            return
        if frame == self.get_parameter('odom_frame').value:
            self.map.add(pts)
            if len(pts) and (not self.recent or stamp > self.recent[-1][0]):
                self.recent.append((stamp, pts))

    def on_odom(self, msg):
        if msg.header.frame_id == self.get_parameter('odom_frame').value:
            t = msg.header.stamp
            p = msg.pose.pose.position
            self.position = t.sec + t.nanosec*1e-9, np.array([p.x, p.y])

    @staticmethod
    def merged(prior, grid):
        result = deepcopy(grid)
        info = result.info
        p, q = info.origin.position, info.origin.orientation
        if grid.header.frame_id != 'map' or abs(q.w) < .999999:
            raise ValueError('unexpected_grid_frame')
        cells = np.asarray(grid.data, dtype=np.int8).reshape(info.height, info.width)
        union, origin = prior.union(cells, np.array([p.x, p.y]), info.resolution)
        info.height, info.width = union.shape
        p.x, p.y = map(float, origin)
        result.data = type(grid.data)('b', union.tobytes())
        return result

    def resume(self, request, response):
        response.result = LoadMap.Response.RESULT_UNDEFINED_FAILURE
        now = self.get_clock().now().nanoseconds*1e-9
        if (self.prior or self.position is None or self.local_grid is None
                or time.monotonic()-self.grid_at > GRID_TIMEOUT_S
                or not 0 <= now-self.position[0] < .5 or len(self.recent) < 8
                or not 0 <= now-self.recent[-1][0] < .6 or now-self.recent[0][0] > 4):
            return response
        try:
            world, cells = checkpoint(self.get_parameter('map_dir').value, request.map_url)
            scan = np.vstack([pts for _, pts in self.recent])
            prior = Prior(world, cells, scan, self.position[1])
            merged = self.merged(prior, self.local_grid)
            if len(self.map) + len(prior.points) > self.map.max_voxels:
                raise ValueError('cloud_capacity')
        except (ValueError, KeyError, IndexError, OSError, TypeError, OverflowError,
                yaml.YAMLError, cv2.error, np.linalg.LinAlgError) as exc:
            self.get_logger().warning('Resume rejected: %s' % exc)
            response.result = LoadMap.Response.RESULT_INVALID_MAP_DATA
            return response
        # Single-threaded executor: no save or scan callback can see half a merge.
        self.map.add(prior.points)
        self.prior, self.grid = prior, merged
        self.preview.publish(merged)
        response.map = merged
        response.result = LoadMap.Response.RESULT_SUCCESS
        return response

    def on_grid(self, message):
        self.local_grid = message
        if self.prior:
            try:
                message = self.merged(self.prior, message)
            except (ValueError, cv2.error) as exc:
                self.grid = None
                self.get_logger().error('Merged grid unavailable: %s' % exc)
                return
            self.preview.publish(message)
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
