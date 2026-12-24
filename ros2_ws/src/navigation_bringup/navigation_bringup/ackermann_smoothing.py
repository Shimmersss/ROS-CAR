"""Corridor-bounded spatial minimum-jerk smoothing for an Ackermann path."""
import math
import time

import numpy as np


KNOT_SPACING = .085
MAX_CORRIDOR_OFFSET = .12
END_RADIUS_RATIO = 1.6  # the last arc leaves steering in reserve to correct a sideways miss


class FootprintGrid:
    def __init__(self, data, origin, resolution, half_length, half_width, circular):
        self.blocked = (data < 0) | (data >= 100)
        self.origin = np.asarray(origin)
        self.spacing = resolution
        self.half_length = half_length
        self.half_width = half_width
        self.circular = circular

    def swept_clear(self, points, headings, min_turn_radius):
        body_radius = self.half_length if self.circular else math.hypot(self.half_length, self.half_width)
        step = float(np.max(np.linalg.norm(np.diff(points, axis=0), axis=1)))
        # Include cell extent and motion between checked poses, including corner rotation.
        margin = self.spacing / math.sqrt(2.) + step * (1. + body_radius/min_turn_radius)
        radius = body_radius + math.sqrt(2.)*margin
        rows, cols = self.blocked.shape
        for point, yaw in zip(points, headings, strict=True):
            left, bottom = np.floor((point - radius - self.origin)/self.spacing).astype(int)
            right, top = np.floor((point + radius - self.origin)/self.spacing).astype(int)
            if left < 0 or bottom < 0 or right >= cols or top >= rows:
                return False
            hit_rows, hit_cols = np.where(self.blocked[bottom:top+1, left:right+1])
            dx = self.origin[0] + (left + hit_cols + .5)*self.spacing - point[0]
            dy = self.origin[1] + (bottom + hit_rows + .5)*self.spacing - point[1]
            c, s = math.cos(yaw), math.sin(yaw)
            along, across = c*dx + s*dy, -s*dx + c*dy
            collision = (dx**2 + dy**2 <= (body_radius + margin)**2 if self.circular else
                         (np.abs(along) <= self.half_length + margin) &
                         (np.abs(across) <= self.half_width + margin))
            if np.any(collision):
                return False
        return True


def second_derivative_terms(count, step, directions):
    lhs = np.diag(np.r_[2., np.full(count-2, 4.), 2.])
    lhs += np.eye(count, k=1) + np.eye(count, k=-1)
    identity = np.eye(count)
    lhs_terms = np.vstack((identity[1] - identity[0], np.diff(identity, n=2, axis=0),
                           identity[-2] - identity[-1]))
    boundary = np.zeros((count, 2))
    boundary[0], boundary[-1] = -step*directions[0], step*directions[1]
    return np.linalg.solve(lhs, 6*lhs_terms), np.linalg.solve(lhs, 6*boundary)


def clamped_samples(knots, step, normalized_second, resolution):
    """Sample a C2 cubic polynomial chain with specified endpoint tangents."""
    count = len(knots)
    second = normalized_second / step**2
    samples = max(3, math.ceil(step / resolution))
    intervals = np.repeat(np.arange(count - 1), samples)
    intervals = np.r_[intervals, count - 2]
    u = np.r_[np.tile(np.linspace(0., 1., samples, endpoint=False), count - 1), 1.][:, None]
    a, b = 1. - u, u
    left, right = second[intervals], second[intervals+1]
    points = a*knots[intervals] + b*knots[intervals+1] + step**2/6*((a**3-a)*left + (b**3-b)*right)
    velocity = (knots[intervals+1] - knots[intervals])/step + step/6*((1-3*a*a)*left + (3*b*b-1)*right)
    acceleration = a*left + b*right
    speed = np.linalg.norm(velocity, axis=1)
    curvature = (velocity[:, 0]*acceleration[:, 1] - velocity[:, 1]*acceleration[:, 0]) / np.maximum(speed, .001)**3
    return points, velocity, speed, curvature


def inside_corridor(points, path, deadline):
    anchors = path[:-1]
    segments = np.diff(path, axis=0)
    lengths_squared = np.sum(segments**2, axis=1)
    for start in range(0, len(points), 32):
        if time.monotonic() > deadline:
            return False
        offset = points[start:start+32, None, :] - anchors[None, :, :]
        alpha = np.sum(offset*segments, axis=2) / lengths_squared
        nearest = offset - np.clip(alpha, 0., 1.)[:, :, None]*segments[None, :, :]
        if np.any(np.min(np.sum(nearest**2, axis=2), axis=1) > MAX_CORRIDOR_OFFSET**2):
            return False
    return True


def smooth_segment(segment, gear, grid, min_turn_radius, deadline):
    xy = segment[:, :2]
    length = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    if length[-1] < .40 or len(segment) < 5:
        return None
    count = int(np.clip(math.ceil(length[-1]/KNOT_SPACING) + 1, 6, 110))
    s = np.linspace(0., length[-1], count)
    reference = np.column_stack([np.interp(s, length, xy[:, i]) for i in (0, 1)])
    start_end = segment[[0, -1], 2]
    tangents = gear * np.column_stack((np.cos(start_end), np.sin(start_end)))
    d2, endpoint_d2 = second_derivative_terms(count, s[1], tangents)
    d3, endpoint_d3 = np.diff(d2, axis=0), np.diff(endpoint_d2, axis=0)
    # Cubic jerk is piecewise constant. Penalize it and the second derivative, including the
    # clamped boundary terms. Uniform spacing lets step factors be absorbed into the weights.
    objective = np.eye(count) + 4.*(d2.T @ d2) + 180.*(d3.T @ d3)
    rhs = reference - 4.*(d2.T @ endpoint_d2) - 180.*(d3.T @ endpoint_d3)
    rhs = rhs[1:-1] - objective[1:-1, :1]*reference[0] - objective[1:-1, -1:]*reference[-1]
    candidate = np.vstack((reference[0], np.linalg.solve(objective[1:-1, 1:-1], rhs), reference[-1]))
    offsets = candidate - reference
    max_offset = float(np.max(np.linalg.norm(offsets, axis=1)))
    if max_offset < .002:
        return None
    scale = min(1., MAX_CORRIDOR_OFFSET / max_offset)
    output_spacing = min(.025, grid.spacing/2.)
    for blend in (1., .72, .49, .30):
        if time.monotonic() > deadline:
            return None
        knots = reference + blend*scale*offsets
        points, velocity, speed, curvature = clamped_samples(knots, s[1], d2@knots + endpoint_d2, output_spacing)
        if np.min(speed) < .45 or np.max(np.abs(curvature)) > 1./min_turn_radius:
            continue
        headings = np.arctan2(gear*velocity[:, 1], gear*velocity[:, 0])
        if (inside_corridor(points, xy, deadline) and grid.swept_clear(points, headings, min_turn_radius)
                and time.monotonic() <= deadline):
            points[[0, -1]] = xy[[0, -1]]
            headings[[0, -1]] = start_end
            return np.column_stack((points, headings)), float(np.max(np.abs(curvature)))
    return None


def relax_end(route, grid, min_turn_radius):
    """Drive straight into the goal instead of turning to its heading, which arrival does not check.

    The planner ends in a full-lock turn to that heading. A car that misses sideways there cannot correct
    it and rocks beside the goal (simulation, 2026-12-24). Unchanged when no gentle, clear arc fits."""
    if len(route) < 5 or not np.isfinite(route).all():
        return route
    steps = np.diff(route[:, :2], axis=0)
    ahead = np.cos(route[:-1, 2])*steps[:, 0] + np.sin(route[:-1, 2])*steps[:, 1]
    first = 0 if (ahead >= 0).all() else int(np.flatnonzero(ahead < 0)[-1]) + 1
    left = np.r_[np.cumsum(np.hypot(*steps.T)[::-1])[::-1], 0.]
    turn = [abs(math.remainder(yaw-route[-1, 2], math.tau)) for yaw in route[first:][left[first:] <= .5, 2]]
    if len(turn) < 3 or max(turn) < .2:
        return route
    for back in (.4, .6, .8, 1., 1.3, 1.6, 2.):
        start = int(np.flatnonzero(left >= min(back, left[first]))[-1])
        x, y, yaw = route[start]
        dx, dy = route[-1, :2] - (x, y)
        along, side = dx*math.cos(yaw)+dy*math.sin(yaw), dy*math.cos(yaw)-dx*math.sin(yaw)
        bend = 2*side/max(along**2+side**2, 1e-9)
        if along > .1 and abs(bend) <= 1/(END_RADIUS_RATIO*min_turn_radius):
            total = 2*math.atan2(side, along)  # heading change of the arc
            length = total/bend if abs(bend) > 1e-6 else along
            s = np.linspace(0., length, max(3, math.ceil(length/.025)+1))
            turned = bend*s
            forward, across = s*np.sinc(turned/math.pi), s*np.sinc(turned/(2*math.pi))*np.sin(turned/2)
            points = np.column_stack((x+forward*math.cos(yaw)-across*math.sin(yaw),
                                      y+forward*math.sin(yaw)+across*math.cos(yaw)))
            points[-1] = route[-1, :2]  # exactly the goal
            if grid.swept_clear(points, yaw+turned, min_turn_radius):
                keep = np.r_[1:len(s)-1:3, len(s)-1]
                return np.vstack((route[:start+1], np.column_stack((points, yaw+turned))[keep]))
        if left[first] <= back:
            break
    return route


def smooth_path(route, grid, min_turn_radius, duration):
    """Smooth independent fixed-gear segments and never replace one that failed validation."""
    if len(route) < 5 or not np.isfinite(route).all():
        return route, []
    distance = np.linalg.norm(np.diff(route[:, :2], axis=0), axis=1)
    if np.any(distance <= 1.e-5):
        return route, []
    direction = np.column_stack((np.cos(route[:-1, 2]), np.sin(route[:-1, 2])))
    gear = np.where(np.sum(np.diff(route[:, :2], axis=0)*direction, axis=1) < 0., -1, 1)
    boundaries = np.r_[0, np.flatnonzero(gear[1:] != gear[:-1]) + 1, len(route)-1]
    deadline = time.monotonic() + duration
    sections, applied = [], []
    for first, last in zip(boundaries[:-1], boundaries[1:]):
        section = route[first:last+1]
        # A short terminal arc at a reversal may not admit a smoother curve under the
        # same heading constraint. In that case keep the neighboring Smac poses intact.
        for left_trim, right_trim in ((0, 0), (0, 1), (1, 0), (1, 1), (0, 2), (2, 0), (2, 2)):
            begin, end = first + left_trim, last - right_trim
            if end - begin < 4 or time.monotonic() > deadline:
                break
            result = smooth_segment(route[begin:end+1], gear[first], grid, min_turn_radius, deadline)
            if result is not None:
                curve, curvature = result
                section = np.vstack((route[first:begin], curve, route[end+1:last+1]))
                applied.append({'first_pose': int(begin), 'last_pose': int(end),
                                'gear': int(gear[first]), 'max_curvature_per_m': curvature})
                break
        sections.append(section if not sections else section[1:])
    return np.vstack(sections), applied
