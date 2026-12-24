"""Short slow move that frees a body the planner sees touching an obstacle.

2026-12-23: a wall cell touched one corner of the planner's footprint. Every plan failed with "Starting point
in lethal space" until someone moved the car by hand. This picks where to back off, from the costmap only.
motion_guard still checks each command against the live scan and may hold it at zero."""
import math

import numpy as np

SPEED = .08          # 0.05 m/s did not move the car
MAX_DISTANCE = .5
STEP = .025
CLEAR = 1.25         # cells; the planner snaps the car to a cell and a 5 degree heading, so less than this may fail
SWING = .015         # a turning body may swing this much closer to a cell it already nearly touches


def blocked_points(data, width, height, resolution, origin_x, origin_y, pose, reach=1.2):
    """Centres of lethal and unknown cells around the car, in the car frame."""
    x, y, yaw = pose
    grid = np.asarray(data, dtype=np.int8).reshape(height, width)
    c0, c1 = (int(math.floor((x+s*reach-origin_x)/resolution)) for s in (-1, 1))
    r0, r1 = (int(math.floor((y+s*reach-origin_y)/resolution)) for s in (-1, 1))
    c0, r0 = max(c0, 0), max(r0, 0)
    part = grid[r0:max(r1+1, 0), c0:max(c1+1, 0)]
    rows, cols = np.nonzero((part == 100) | (part < 0))
    dx = origin_x+(cols+c0+.5)*resolution-x
    dy = origin_y+(rows+r0+.5)*resolution-y
    c, s = math.cos(yaw), math.sin(yaw)
    return np.column_stack((c*dx+s*dy, -s*dx+c*dy))


def depth(points, half_x, half_y):
    """How far each point is inside the box (negative: outside)."""
    return np.minimum(half_x-np.abs(points[:, 0]), half_y-np.abs(points[:, 1]))


def moved(points, distance, curvature, axle_x):
    """Points seen from the car after it drove `distance` (signed) with the rear axle on the arc."""
    turn = distance*curvature
    if abs(turn) < 1e-9:
        ax, ay = distance, 0.
    else:
        ax, ay = math.sin(turn)/curvature, (1-math.cos(turn))/curvature
    c, s = math.cos(turn), math.sin(turn)
    x, y = points[:, 0]-axle_x-ax, points[:, 1]-ay
    return np.column_stack((c*x+s*y+axle_x, -s*x+c*y))


def touching(points, half_x, half_y, resolution):
    """Same margin as free_distance: in between, planning failed and nothing moved (simulated, 2026-12-23)."""
    grow = CLEAR*resolution
    return bool(len(points)) and bool((depth(points, half_x+grow, half_y+grow) > 0).any())


def free_distance(points, half_x, half_y, resolution, sign, curvature, axle_x=0., limit=MAX_DISTANCE):
    """Shortest move this way that frees the body without pressing on any cell; None if there is none."""
    grow, clear = .5*resolution, CLEAR*resolution
    allowed = np.maximum(depth(points, half_x+grow, half_y+grow), 0.)+(SWING if curvature else 1e-6)
    for i in range(1, int(round(limit/STEP))+1):
        now = moved(points, sign*i*STEP, curvature, axle_x)
        if (depth(now, half_x+grow, half_y+grow) > allowed).any():
            return None
        if not (depth(now, half_x+clear, half_y+clear) > 0).any():
            return i*STEP
    return None


def plan(points, half_x, half_y, resolution, min_turn_radius, axle_x=0.):
    """(sign, curvature, distance) of the shortest way out, or None. Straight and backward win ties."""
    best = None
    for curvature in (0., 1./min_turn_radius, -1./min_turn_radius):
        for sign in (-1, 1):
            distance = free_distance(points, half_x, half_y, resolution, sign, curvature, axle_x)
            if distance is None:
                continue
            cost = distance+(.05 if curvature else 0.)
            if best is None or cost < best[0]-1e-9:
                best = cost, (sign, curvature, distance)
    return best and best[1]
