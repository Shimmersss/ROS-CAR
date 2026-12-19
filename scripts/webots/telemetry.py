"""Read-only Nav2 telemetry. Never feed simulation truth back to the planner."""
import math


def point(position):
    return [round(position.x, 4), round(position.y, 4)]


class Paths:
    def __init__(self, node):
        from nav_msgs.msg import Path
        from visualization_msgs.msg import MarkerArray
        self.node = node
        self.plan = []
        self.optimal = []
        self.updated = -math.inf
        self.segment = []
        self.segment_at = -math.inf
        node.create_subscription(Path, '/transformed_global_plan', self.active_path, 1)
        node.create_subscription(Path, '/plan', self.global_path, 1)
        node.create_subscription(MarkerArray, '/trajectories', self.local_path, 1)

    def active_path(self, msg):
        self.segment = ([point(p.pose.position) for p in msg.poses]
                        if msg.header.frame_id == 'map' else [])
        self.segment_at = self.node.sim_time

    def global_path(self, msg):
        self.segment = []
        self.plan = ([point(p.pose.position) for p in msg.poses]
                     if msg.header.frame_id == 'map' else [])

    def local_path(self, msg):
        self.optimal = [point(m.pose.position) for m in msg.markers
                        if m.header.frame_id == 'map' and m.ns == 'Optimal Trajectory' and m.action == 0]
        self.updated = self.node.sim_time

    def snapshot(self):
        n = self.node
        if n.state != -1:
            self.plan = []
            self.segment = []
            self.optimal = []
        cruise = getattr(n, 'cruise', None)
        return dict(reverse_cap=getattr(cruise, 'reverse_cap', None),
                    reverse_left=getattr(cruise, 'remaining', 0.),
                    reversing=getattr(cruise, 'reversing', False),
                    raw_v=getattr(n, 'cmd', (0., 0.))[0],
                    profile=[(round(s, 4), round(v, 4)) for s, v in getattr(cruise, 'profile', [])],
                    cap=getattr(cruise, 'cap', None), reason=getattr(cruise, 'reason', None),
                    plan=self.plan, optimal=self.optimal if 0 <= n.sim_time-self.updated < .25 else [],
                    veto=getattr(getattr(n, 'crossing', None), 'reason', None))
