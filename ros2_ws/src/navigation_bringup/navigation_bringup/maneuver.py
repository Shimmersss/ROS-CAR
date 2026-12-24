"""Track reverse legs and sharp turns along the planned arcs. No motion authority.

MPPI averages random forward and reverse samples. At a direction change or with a large heading
error they cancel out, and it dithered around zero for many seconds (simulation, 2026-12-23).
There the planned path decides the gear and this tracker the steering; MPPI keeps the open road."""
import math

LOOKAHEAD = .30
STALLED_MPS, STALLED_S = .06, .4
SHARP, STRAIGHT = .5, .2   # heading error (rad) that starts and ends tracking
FLOOR = .08                # the real car does not move below this
# Nav2 counts a direction change as reached by position, but continues only within .45 rad of its
# heading. Legs shorter than that tolerance left a single point and no steering: the car rocked straight
# back and forth for 10 s (2026-12-24). Turn on the spot in short full-lock legs instead.
PIVOT_NEAR, PIVOT_TURN, PIVOT_REACH, PIVOT_STUCK_S = .15, .35, .05, 1.5


class Maneuver:
    def __init__(self, radius):
        self.radius = radius
        self.reset()

    def reset(self):
        self.active, self.slow_since = False, None
        self.leg, self.leg_at = 0, None  # gear of the current pivot leg, (x, y, since) of its last move

    def pivot(self, pose, point, end, now):
        x, y, yaw = pose
        turn = math.remainder(end-yaw, math.tau)
        if math.dist(point, (x, y)) > PIVOT_NEAR or abs(turn) < PIVOT_TURN:
            self.leg, self.leg_at = 0, None
            return None
        ahead = (point[0]-x)*math.cos(yaw)+(point[1]-y)*math.sin(yaw)
        if self.leg_at is None or math.dist(self.leg_at[:2], (x, y)) > .01:
            self.leg_at = x, y, now
        if not self.leg or abs(ahead) > PIVOT_REACH:
            self.leg = 1 if ahead >= 0 else -1
        elif now-self.leg_at[2] > PIVOT_STUCK_S:  # no room on this side
            self.leg, self.leg_at = -self.leg, (x, y, now)
        return self.leg, math.copysign(1/self.radius, turn*self.leg)

    def step(self, pose, path, raw, now, end=None):
        """(gear, curvature) while tracking, None when MPPI should drive."""
        if pose and len(path) == 1 and end is not None:
            return self.pivot(pose, path[0], end, now)
        self.leg, self.leg_at = 0, None
        if not pose or len(path) < 2:
            return None
        x, y, yaw = pose
        i = min(range(len(path)), key=lambda k: math.dist(path[k], (x, y)))
        a, b = (path[i], path[i+1]) if i+1 < len(path) else (path[-2], path[-1])
        if math.dist(a, b) < 1e-3:
            return None
        travel = math.atan2(b[1]-a[1], b[0]-a[0])
        gear = 1 if math.cos(travel-yaw) >= 0 else -1
        error = abs(math.remainder(travel-yaw+(0. if gear > 0 else math.pi), math.tau))
        aside = abs((x-a[0])*math.sin(travel)-(y-a[1])*math.cos(travel))
        if abs(raw) >= STALLED_MPS:
            self.slow_since = None
        elif self.slow_since is None:
            self.slow_since = now
        stalled = self.slow_since is not None and now-self.slow_since >= STALLED_S
        if gear < 0 or error > SHARP or stalled:
            self.active = True
        elif self.active and error < STRAIGHT and aside < .10 and abs(raw) >= STALLED_MPS:
            self.active = False
        if not self.active:
            return None
        target = next((p for p in path[i:] if math.dist(p, (x, y)) >= LOOKAHEAD), None)
        if target is None:  # Extend the last segment so the steering stays defined at its end.
            (px, py), (qx, qy) = path[-2], path[-1]
            size = math.dist(path[-2], path[-1])
            if size < 1e-3:
                return None
            target = qx+(qx-px)/size*LOOKAHEAD, qy+(qy-py)/size*LOOKAHEAD
        dx, dy = target[0]-x, target[1]-y
        ahead, left = dx*math.cos(yaw)+dy*math.sin(yaw), dy*math.cos(yaw)-dx*math.sin(yaw)
        if ahead*gear <= .02:
            bend = math.copysign(1/self.radius, left)
        else:
            bend = max(-1/self.radius, min(1/self.radius, 2*left/(ahead**2+left**2)))
        return gear, bend
