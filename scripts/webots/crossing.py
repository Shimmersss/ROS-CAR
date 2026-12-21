"""Webots-only moving obstacle veto. Inputs are ROS scans and localization, never scene poses."""
from collections import deque
import math


def clusters(scan, mount):
    # Forward sector only. Split discontinuities before testing apparent motion.
    group = []
    for i, r in enumerate(scan.ranges):
        a = scan.angle_min + scan.angle_increment * i
        point = None
        if abs(a) < 1.4 and scan.range_min <= r <= min(1.6, scan.range_max):
            point = (mount[0] + r * math.cos(a), mount[1] + r * math.sin(a))
        if group and (not point or math.dist(group[-1], point) > .08):
            if len(group) >= 3:
                yield group
            group = []
        if point:
            group.append(point)
    if len(group) >= 3:
        yield group


def transform(x, y, pose, inverse=False):
    px, py, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    if inverse:
        return c*(x-px) + s*(y-py), c*(y-py) - s*(x-px)
    return px + c*x - s*y, py + s*x + c*y


def mapped_side(group, pose, node):
    """Test only the extra side buffer. Never suppress frontal or moving returns."""
    if node is None or node.map_info is None or node.map_data is None:
        return False
    info = node.map_info
    origin, r = info.origin.position, info.resolution
    radius = math.ceil(.10/r)
    for point in (group[0], group[len(group)//2], group[-1]):
        x, y = transform(*point, pose)
        u, v = math.floor((x-origin.x)/r), math.floor((y-origin.y)/r)
        if not any(node.map_data[j*info.width+i] >= 65
                   for j in range(max(0, v-radius), min(info.height, v+radius+1))
                   for i in range(max(0, u-radius), min(info.width, u+radius+1))):
            return False
    return True


class Crossing:
    def __init__(self, profile):
        self.mount = profile['geometry']['lidar_xyz_from_rear_m']
        front, half = profile['footprint'][0]
        self.reach, self.half = front + .42, half + .035
        self.history = deque(maxlen=12)
        self.stamp = self.until = self.last_veto = -math.inf
        self.reason = None
        self.front = front
        self.turn_radius = profile['turn_radius']
        self.clearance = 0.

    def observe(self, scan, pose, node=None):
        stamp = (scan.header.stamp.sec * 1_000_000_000 + scan.header.stamp.nanosec) / 1_000_000_000
        if (scan.header.frame_id != 'mid360_scan' or pose is None or not scan.ranges
                or not all(math.isfinite(p) for p in pose) or not scan.angle_increment > 0
                or not any(scan.range_min <= r <= scan.range_max for r in scan.ranges)):
            self.stamp = -math.inf
            self.history.clear()
            return
        if stamp <= self.stamp:
            return
        if stamp - self.stamp > .35:
            self.history.clear()
        self.stamp = stamp
        self.clearance = math.inf
        for i, r in enumerate(scan.ranges):
            if not scan.range_min <= r <= scan.range_max:
                continue
            angle = scan.angle_min + i*scan.angle_increment
            x = self.mount[0] + r*math.cos(angle)
            if x > 0 and abs(self.mount[1] + r*math.sin(angle)) <= self.half + .27:
                self.clearance = min(self.clearance, x-self.front)
        old = next(((stamp-t, points) for t, points in reversed(self.history)
                    if .30 <= stamp-t <= .55), None)
        centers = []
        for group in clusters(scan, self.mount):
            xs, ys = zip(*group)
            x = (min(xs)+max(xs))/2
            y = (min(ys)+max(ys))/2
            if math.hypot(max(xs)-min(xs), max(ys)-min(ys)) > .85:
                continue
            # Reserve braking room for compact returns beside the forward lane
            # before their speed can be inferred from several scans.
            if (min(xs) > .05 and min(abs(v) for v in ys) < .84
                    and not mapped_side(group, pose, node)):
                # Start slowing before a compact side return enters the lane.
                # Keep one turn radius for steering and taper toward the lane.
                side = max(0., min(abs(v) for v in ys)-self.half)
                reserve = min(self.turn_radius, side)
                self.clearance = min(self.clearance, min(xs)-self.front-reserve)
            # Match both visible sides. Changing occlusion of a chair can shift
            # its centroid by several cm while one edge stays fixed.
            centers.append((transform(x, y, pose), [transform(*p, pose) for p in group]))
            if not old or not old[1] or min(xs) > self.reach:
                continue
            dt, points = old
            match = min(points, key=lambda q: math.dist(centers[-1][0], q[0]))
            ox, oy = transform(*match[0], pose, inverse=True)
            vy = (y-oy)/dt
            if abs(x-ox) > .12 or not .10 <= abs(vy) <= 1.0:
                continue
            previous = [transform(*p, pose, inverse=True)[1] for p in match[1]]
            edges = (min(ys)-min(previous), max(ys)-max(previous))
            if any(shift*math.copysign(1., vy) < .05*dt for shift in edges):
                continue
            # Test the swept lateral interval over the next 1.25 seconds.
            if min(ys)+min(0., 1.25*vy) <= self.half and max(ys)+max(0., 1.25*vy) >= -self.half:
                self.until = stamp + .35
        self.history.append((stamp, centers))

    def limit(self, now, command_at, v, w):
        reason = None
        if not 0 <= now - self.stamp <= .35:
            reason = 'scan unavailable'
        elif now <= self.until:
            reason = 'crossing'
        if reason:
            self.last_veto = now
        if self.reason != reason:
            print(f'Yield t={now:.3f} {reason or "clear"}', flush=True)
            self.reason = reason
        if reason or command_at <= self.last_veto:
            return 0., 0.
        return v, w
