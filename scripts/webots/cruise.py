"""Webots MPPI adapter using the same spatial profile as saved-map navigation."""
import math
from navigation_bringup.speed_profile import (
    ACCEL, CRUISE_MIN, MAX_SPEED, reverse_leg, reverse_limit, sample, speed_profile)


class Cruise:
    def __init__(self, node, profile):
        from nav2_msgs.msg import SpeedLimit
        self.msg = SpeedLimit
        self.publisher = node.create_publisher(SpeedLimit, '/simulation/speed_limit', 1)
        self.decel = profile['coast_decel']
        self.cap, self.reason, self.sent = CRUISE_MIN, 'waiting', -math.inf
        self.speed, self.time, self.accel = 0., None, 0.
        self.profile = []

    def apply(self, n, v, w, rear_clear=None):
        goal = None
        if n.state == -1 and n.target is not None and 0 <= n.sim_time-n.crossing.stamp <= .35:
            p = n.target.pose.position
            goal = (p.x, p.y)
        dt = .032 if self.time is None else max(0., min(.1, n.sim_time-self.time))
        self.time = n.sim_time
        self.profile, self.reason = speed_profile(n.estimate, goal, n.display_paths.plan,
                                                  n.crossing.clearance, self.decel, self.speed)
        # Preview the next 500 ms. Nav2 SpeedLimit=0 means unlimited, never stop.
        preview = self.speed*.50 + .5*ACCEL*.50**2
        cap = round(min(MAX_SPEED, max(CRUISE_MIN, sample(self.profile, preview))), 3)
        # Humble applies one SpeedLimit ratio to both vx_min and vx_max.
        # Restore the configured reverse range on reverse prefixes only. The
        # bridge still enforces the forward envelope, including during replans.
        active = n.display_paths
        fresh = 0 <= n.sim_time-getattr(active, 'segment_at', -math.inf) < .25
        self.remaining = reverse_leg(n.estimate, active.segment) if goal and fresh else 0.
        self.reversing = self.remaining > .045 and self.reason != 'waiting'
        clear = (self.reversing and rear_clear is not None and n.local_grid_fresh()
                 and rear_clear(n.local_grid, n.estimate, distance=min(.34, self.remaining)+.02))
        self.reverse_cap = reverse_limit(self.remaining, clear)
        if self.reversing:
            cap = CRUISE_MIN
        solver = MAX_SPEED if self.reversing else cap
        if solver != getattr(self, 'solver', None) or n.sim_time-self.sent >= .2:
            self.solver = solver
            self.publisher.publish(self.msg(percentage=False, speed_limit=solver))
            self.sent = n.sim_time
        self.cap = cap
        if goal is None or self.reason == 'waiting':
            self.speed = self.accel = 0.
            return 0., 0.
        if v <= 0:
            self.speed = self.accel = 0.
            if v < -self.reverse_cap:
                return -self.reverse_cap, w*(-self.reverse_cap/v)
            return v, w
        # Smooth acceleration only. Never postpone a slower MPPI request or veto.
        self.accel = min(ACCEL, self.accel + 1.2*dt)
        limited = min(v, cap, self.speed+self.accel*dt)
        if limited < self.speed-.04:
            self.accel = 0.
        self.speed = limited
        return limited, w*limited/v
