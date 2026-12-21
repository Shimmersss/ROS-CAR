"""Saved-map MPPI configuration and local cruise envelope. No motion authority."""
import math
from pathlib import Path
import yaml
from .speed_profile import reverse_leg, reverse_limit, sample, speed_profile


def configure(root, nav, safety, forward, reverse, radius, *, motion_enabled=True):
    if not (.0 < forward <= .50 and forward <= float(safety['max_linear_mps'])
            and .0 < reverse <= .30 and reverse <= float(safety['max_reverse_mps'])):
        raise ValueError('MPPI speeds exceed controller or guard limits')
    # The standalone guard checks its own calibration before any authorization.
    if (motion_enabled or safety.get('motion_enabled') is not False) and (forward > .10 or reverse > .08) and not all(
            safety.get(k) is True for k in ('mount_calibrated', 'geometry_confirmed', 'stopping_model_confirmed')):
        raise ValueError('Elevated MPPI limits require confirmed safety parameters')
    if reverse > .08 and float(safety['max_reverse_mps']) < reverse + .02:
        raise ValueError('Fast reverse requires 0.02 m/s wheel feedback headroom')
    if forward > .10 and float(safety['max_linear_mps']) < forward + .02:
        raise ValueError('Fast cruise requires 0.02 m/s wheel feedback headroom')
    controller = nav['controller_server']['ros__parameters']
    if controller['controller_frequency'] != 20.:
        raise ValueError('MPPI requires 20 Hz')
    plugin = yaml.safe_load((Path(root)/'config/mppi.yaml').read_text())
    plugin.update(vx_max=forward, vx_min=-reverse, time_steps=60, prune_distance=2.4,
                  wz_max=min(1., float(safety['max_angular_rps'])), transform_tolerance=.5,
                  vx_std=.09, wz_std=.20, inversion_xy_tolerance=.07, inversion_yaw_tolerance=.55)
    plugin['AckermannConstraints']['min_turning_r'] = radius
    plugin['PathFollowCritic'].update(cost_weight=14., offset_from_furthest=4)
    controller.update(FollowPath=plugin, speed_limit_topic='/navigation/speed_limit')
    controller['progress_checker'].update(required_movement_radius=.06, movement_time_allowance=4.)
    nav['local_costmap']['local_costmap']['ros__parameters']['update_frequency'] = 10.


def bounds(pose, path, front, rear, speed, decel, forward, reverse):
    """MPPI publishes its current segment in odom. Never target a later gear."""
    if not pose or len(path) < 2:
        return 0., 0., False
    profile, reason = speed_profile(pose, path[-1], path, front, decel, speed)
    # A reverse prefix intentionally has no forward speed samples.
    if not profile and reason != 'cusp':
        return 0., 0., False
    left = reverse_leg(pose, path)
    if left > .045:
        clear = rear >= min(.34, left) + .02
        return min(.10, forward), min(reverse, reverse_limit(left, clear)), True
    if not profile:
        return min(.10, forward), min(.08, reverse), False
    return min(forward, max(.10, sample(profile, speed*.5 + .0475))), min(.08, reverse), False


def clearance(grid, pose, half_x, half_y):
    """Profile preview only. The guard still checks the scan and measured braking."""
    import numpy as np
    info = grid.info
    origin = info.origin
    r = info.resolution
    if (grid.header.frame_id != 'odom' or not .001 <= r <= .5
            or len(grid.data) != info.width*info.height or not info.width or not info.height
            or not .999999 <= abs(origin.orientation.w) <= 1.000001
            or not all(map(math.isfinite, (origin.position.x, origin.position.y)))):
        return 0., 0.
    x, y, yaw = pose
    dx, dy = x-origin.position.x, y-origin.position.y
    edge = min(dx, dy, info.width*r-dx, info.height*r-dy)
    if not math.isfinite(edge) or edge < math.hypot(half_x+.36, half_y):
        return 0., 0.
    costs = np.asarray(grid.data).reshape(info.height, info.width)
    rows, cols = np.nonzero((costs >= 99) | (costs < 0))
    u, v = (cols+.5)*r-dx, (rows+.5)*r-dy
    c, s = math.cos(yaw), math.sin(yaw)
    margin = r/math.sqrt(2.)
    along = (c*u+s*v)[np.abs(c*v-s*u) <= half_y+margin]
    return tuple(max(0., float(a[a >= 0].min(initial=edge))-half_x-margin)
                 for a in (along, -along))


class Preview:
    def __init__(self, node):
        from nav_msgs.msg import OccupancyGrid, Odometry, Path
        self.node = node
        self.path = self.grid = self.odom = None
        node.create_subscription(Path, '/transformed_global_plan', self.plan, 1)
        node.create_subscription(Odometry, '/navigation/lio_odom', self.position, 1)
        node.create_subscription(OccupancyGrid, '/local_costmap/costmap', self.costmap, 1)

    def plan(self, msg):
        self.path = msg

    def position(self, msg):
        self.odom = msg

    def costmap(self, msg):
        self.grid = msg

    def limits(self, speed, forward, reverse):
        now = self.node.get_clock().now().nanoseconds
        def fresh(msg, age):
            if msg is None or msg.header.frame_id != 'odom':
                return False
            stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
            return stamp > 0 and 0 <= now-stamp <= age*1e9
        if (not fresh(self.path, .5) or not fresh(self.odom, .5)
                or self.odom.child_frame_id != 'base_footprint'):
            return 0., 0., False
        p = self.odom.pose.pose
        q = p.orientation
        path = [(a.pose.position.x, a.pose.position.y) for a in self.path.poses]
        pose = p.position.x, p.position.y, 2*math.atan2(q.z, q.w)
        if (not .99 <= math.hypot(q.z, q.w) <= 1.01 or not all(map(math.isfinite, pose))
                or any(not math.isfinite(x) or not math.isfinite(y) for x, y in path)):
            return 0., 0., False
        param = lambda name: self.node.get_parameter(name).value
        front, rear = (clearance(self.grid, pose, param('half_x'), param('half_y'))
                       if fresh(self.grid, .75) else (0., 0.))
        return bounds(pose, path, front, rear, speed, param('preview_decel'), forward, reverse)
