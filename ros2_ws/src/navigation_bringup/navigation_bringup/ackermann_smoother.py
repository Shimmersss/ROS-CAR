"""Nav2 SmoothPath action for the guarded Ackermann goal navigator."""
import math
import time

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import SmoothPath
from nav_msgs.msg import OccupancyGrid, Path
import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionServer, GoalResponse
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time

from .ackermann_smoothing import FootprintGrid, relax_end, smooth_path


def yaw_of(q):
    return math.atan2(2. * (q.w*q.z + q.x*q.y), 1. - 2. * (q.y*q.y + q.z*q.z))


class AckermannSmoother(Node):
    def __init__(self):
        super().__init__('ackermann_smoother')
        readonly = ParameterDescriptor(read_only=True)
        self.turn_radius = self.declare_parameter('min_turn_radius_m', 0., readonly).value
        self.half_width = self.declare_parameter('footprint_half_width_m', 0., readonly).value
        self.half_length = self.declare_parameter('footprint_half_length_m', 0., readonly).value
        self.circular = self.declare_parameter('circular_footprint', False, readonly).value
        if not all(math.isfinite(value) and value > 0.
                   for value in (self.turn_radius, self.half_width, self.half_length)):
            raise ValueError('Ackermann smoother requires the configured costmap footprint and turning radius')
        self.grid = None
        self.grid_at = self.grid_stamp = 0.
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.update_grid,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.server = ActionServer(self, SmoothPath, 'smooth_path', self.smooth,
                                   goal_callback=self.accept)

    def accept(self, request):
        if request.smoother_id == 'ackermann_jerk' and request.path.header.frame_id == 'map':
            return GoalResponse.ACCEPT
        return GoalResponse.REJECT

    def update_grid(self, msg):
        info = msg.info
        origin, q = info.origin.position, info.origin.orientation
        if (msg.header.frame_id != 'map' or not math.isfinite(info.resolution) or info.resolution <= 0.
                or not math.isfinite(origin.x) or not math.isfinite(origin.y)
                or info.width == 0 or info.height == 0 or len(msg.data) != info.width * info.height
                or not all(abs(axis) < 1.e-6 for axis in (q.x, q.y, q.z))
                or not abs(abs(q.w)-1.) <= 1.e-6):
            self.grid = None
            return
        cells = np.asarray(msg.data).reshape(info.height, info.width)
        self.grid = FootprintGrid(cells, (origin.x, origin.y), info.resolution,
                                  self.half_length, self.half_width, self.circular)
        self.grid_at = time.monotonic()
        self.grid_stamp = Time.from_msg(msg.header.stamp).nanoseconds

    def smooth(self, handle):
        started = time.monotonic()
        request = handle.request
        path = request.path
        duration = request.max_smoothing_duration
        budget = min(duration.sec + duration.nanosec * 1.e-9, .35)
        age = (self.get_clock().now().nanoseconds - self.grid_stamp)*1.e-9
        if self.grid is not None and started-self.grid_at <= 2.5 and 0. <= age <= 2.5 and budget > 0.:
            poses = np.array([(p.pose.position.x, p.pose.position.y, yaw_of(p.pose.orientation))
                              for p in path.poses])
            relaxed = relax_end(poses, self.grid, self.turn_radius)
            try:
                output, sections = smooth_path(relaxed, self.grid, self.turn_radius,
                                               max(.05, budget-(time.monotonic()-started)))
            except np.linalg.LinAlgError:
                output, sections = relaxed, []
            if sections or relaxed is not poses:
                path = Path(header=path.header)
                for x, y, yaw in output:
                    pose = PoseStamped(header=path.header)
                    pose.pose.position.x, pose.pose.position.y = float(x), float(y)
                    pose.pose.orientation.z = math.sin(yaw/2.)
                    pose.pose.orientation.w = math.cos(yaw/2.)
                    path.poses.append(pose)
                self.get_logger().info(f'Smoothed {len(sections)} fixed-direction path segments')
        handle.succeed()
        elapsed = Duration(seconds=time.monotonic()-started).to_msg()
        return SmoothPath.Result(path=path, was_completed=True, smoothing_duration=elapsed)


def main():
    rclpy.init()
    node = AckermannSmoother()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.server.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
