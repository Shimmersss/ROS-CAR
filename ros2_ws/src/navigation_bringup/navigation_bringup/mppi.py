"""Saved-map MPPI configuration and local cruise envelope. No motion authority."""
import math
from pathlib import Path
import yaml
from .speed_profile import approach_speed, reverse_leg, reverse_limit, sample, speed_profile


# The guard faults when the wheels turn faster than max_angular_rps. In the 2026-12-17 drives they
# exceeded the largest command of the last second by up to 1.68 times at curvatures <= 1/0.5 m
# (right turns run tighter than commanded), so a command may only use this share of the limit.
YAW_FEEDBACK_RATIO = 1.68
# A car cannot correct a sideways miss at a direction change. With 7 cm it stood at the end of the
# reverse leg until the 10 s progress check failed (simulation, 2026-12-23).
CUSP_TOLERANCE = .10
CREEP = .10, .08  # forward, reverse
SWEEP_STEP, SWEEP_REACH = .05, 1.5
# The guard checks every arc the driver may still hold (0.5 s) again from the car's new position, and the
# wheels turn up to about a fifth tighter to the right than commanded. A command must stay clear for both.
DRIVER_HOLD_S, TIGHTER = .5, 1.2


def yaw_limit(safety):
    """Largest yaw rate to command so the wheel feedback stays inside the guard's model."""
    return min(1., float(safety['max_angular_rps'])/YAW_FEEDBACK_RATIO)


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
                  wz_max=yaw_limit(safety), transform_tolerance=.5,
                  vx_std=.09, wz_std=.20, inversion_xy_tolerance=CUSP_TOLERANCE, inversion_yaw_tolerance=.45)
    plugin['AckermannConstraints']['min_turning_r'] = radius
    plugin['PathFollowCritic'].update(cost_weight=14., offset_from_furthest=4)
    controller.update(FollowPath=plugin, speed_limit_topic='/navigation/speed_limit')
    # A three-point turn stops at every direction change; 4 s counted those as "no progress" and
    # replanned five times in one turn (2026-12-23).
    controller['progress_checker'].update(required_movement_radius=.06, movement_time_allowance=5.)
    # The adapter stops when this map is older than 0.75 s. At 2 Hz it came every 0.6 s, and with frames
    # arriving late the car drove 13 m in pulses of 0.3 s (one simulator start, 2026-12-24).
    nav['local_costmap']['local_costmap']['ros__parameters'].update(update_frequency=10., publish_frequency=5.)
    # Someone stepping into the path is seen by the 2 Hz path check, not a second later.
    nav['global_costmap']['global_costmap']['ros__parameters']['update_frequency'] = 2.


def bounds(pose, path, front, rear, speed, decel, forward, reverse, reaction=.35):
    """MPPI publishes its current segment in odom. Never target a later gear."""
    if not pose or not path:
        return 0., 0., False
    if len(path) < 2:  # Beside the last point of a segment: keep creeping, do not freeze.
        return min(CREEP[0], forward), min(CREEP[1], reverse), False
    profile, reason = speed_profile(pose, path[-1], path, front, decel, speed, reaction)
    # A reverse prefix intentionally has no forward speed samples.
    if not profile and reason != 'cusp':
        return 0., 0., False
    left = reverse_leg(pose, path)
    if left > .045:
        room = max(CREEP[1], approach_speed(rear-.05, decel, reaction))
        return min(CREEP[0], forward), min(reverse, room, reverse_limit(left, True)), True
    if not profile:
        return min(CREEP[0], forward), min(CREEP[1], reverse), False
    return min(forward, max(.10, sample(profile, speed*.5 + .0475))), min(CREEP[1], reverse), False


def obstacles(grid, pose):
    """Occupied and unknown cells around the car in its own frame, with the distance to the map edge.

    Only lethal cells count: cost 99 is already widened by the half width of the car, and widening
    it a second time left 0.10 m/s in every normal corridor."""
    import numpy as np
    info = grid.info
    origin = info.origin
    r = info.resolution
    if (grid.header.frame_id != 'odom' or not .001 <= r <= .5
            or len(grid.data) != info.width*info.height or not info.width or not info.height
            or not .999999 <= abs(origin.orientation.w) <= 1.000001
            or not all(map(math.isfinite, (origin.position.x, origin.position.y)))):
        return None
    x, y, yaw = pose
    dx, dy = x-origin.position.x, y-origin.position.y
    edge = min(dx, dy, info.width*r-dx, info.height*r-dy)
    if not math.isfinite(edge) or edge <= 0.:
        return None
    costs = np.asarray(grid.data).reshape(info.height, info.width)
    rows, cols = np.nonzero((costs >= 100) | (costs < 0))
    u, v = (cols+.5)*r-dx, (rows+.5)*r-dy
    c, s = math.cos(yaw), math.sin(yaw)
    return np.column_stack([c*u+s*v, c*v-s*u]), edge, r


def swept(around, x, y, yaw, arc, half_x, half_y):
    """Distance the body travels through these poses (car frame) before it touches a cell."""
    import numpy as np
    cells, edge, r = around
    end = max(0., min(float(arc[-1]), edge-math.hypot(half_x, half_y)))
    if not len(cells):
        return end
    dx, dy = cells[:, 0]-x[:, None], cells[:, 1]-y[:, None]
    c, s = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
    hit = ((np.abs(dx*c+dy*s) <= half_x+r/2) & (np.abs(dy*c-dx*s) <= half_y+r/2)).any(1)
    return min(end, max(0., float(arc[hit.argmax()])-SWEEP_STEP)) if hit.any() else end


def path_room(around, pose, path, half_x, half_y):
    """Free distance along the planned path. Straight ahead of a turning car is usually a wall."""
    import numpy as np
    p = np.asarray(path, float)
    if around is None or len(p) < 2:
        return 0.
    p = p[int(np.argmin(np.hypot(p[:, 0]-pose[0], p[:, 1]-pose[1]))):]
    keep = np.concatenate([[True], np.hypot(*np.diff(p, axis=0).T) > 1e-3])
    p = p[keep]
    if len(p) < 2:
        return edge_room(around, half_x, half_y)
    step = np.diff(p, axis=0)
    yaw = np.arctan2(step[:, 1], step[:, 0])
    arc = np.concatenate([[0.], np.cumsum(np.hypot(*step.T))])
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = p[:, 0]-pose[0], p[:, 1]-pose[1]
    # The body is symmetric about its center, so a reverse leg needs no flipped heading.
    room = swept(around, c*dx+s*dy, c*dy-s*dx, np.append(yaw, yaw[-1])-pose[2], arc, half_x, half_y)
    # A clear path that ends (goal or direction change) is limited by its end, not by an obstacle.
    return edge_room(around, half_x, half_y) if room >= arc[-1]-1e-6 else room


def edge_room(around, half_x, half_y):
    return max(0., around[1]-math.hypot(half_x, half_y))


def arc_room(around, bend, gear, half_x, half_y, axle):
    """Free distance on the arc of one command, turning about the rear axle like the guard's check."""
    import numpy as np
    if around is None:
        return 0.
    s = gear*np.arange(0., SWEEP_REACH+SWEEP_STEP, SWEEP_STEP)
    turn = bend*s
    x = axle+s*np.sinc(turn/math.pi)-axle*np.cos(turn)
    y = s*np.sinc(turn/(2*math.pi))*np.sin(turn/2)-axle*np.sin(turn)
    return swept(around, x, y, turn, np.abs(s), half_x, half_y)


class Preview:
    def __init__(self, node):
        from nav_msgs.msg import OccupancyGrid, Odometry, Path
        self.node = node
        self.path = self.grid = self.odom = None
        self.around = None
        self.view = None, [], None  # pose, current path segment and its end heading, if valid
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
        self.view, self.around = (None, [], None), None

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
        end = self.path.poses[-1].pose.orientation if path else None
        self.view = pose, path, 2*math.atan2(end.z, end.w) if path else None
        param = lambda name: self.node.get_parameter(name).value
        self.around = obstacles(self.grid, pose) if fresh(self.grid, .75) else None
        room = path_room(self.around, pose, path, param('half_x'), param('half_y'))
        return bounds(pose, path, room, room, speed, param('preview_decel'), forward, reverse,
                      param('preview_reaction_s'))

    def arc_limit(self, v, w):
        """Fastest speed at this curvature that the guard's stopping check on the same arc accepts."""
        param = lambda name: self.node.get_parameter(name).value
        room = min(arc_room(self.around, w/v*tighter, 1 if v > 0 else -1, param('half_x'), param('half_y'),
                            param('rear_axle_x_m')) for tighter in (1., TIGHTER))
        return max(CREEP[v < 0], approach_speed(room-.05, param('preview_decel'),
                                                param('preview_reaction_s')+DRIVER_HOLD_S))
