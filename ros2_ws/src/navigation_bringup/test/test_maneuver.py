import math
import unittest

from navigation_bringup.maneuver import Maneuver

R = .5


def drive(path, pose, gear, seconds=8., speed=.2):
    """Follow with an ideal car; returns the closest approach to the end and all gears."""
    track, (x, y, yaw), best, gears = Maneuver(R), pose, math.inf, set()
    for i in range(int(seconds/.05)):
        step = track.step((x, y, yaw), path, 0., i*.05)
        if step:
            gears.add(step[0])
            v = step[0]*speed
            yaw += v*step[1]*.05
            x, y = x+v*math.cos(yaw)*.05, y+v*math.sin(yaw)*.05
        best = min(best, math.dist((x, y), path[-1]))
        if best < .05:
            break
    return best, gears


# Start of the route the car could not follow on 2026-12-24: 9 cm legs, a direction change after each.
SHUTTLE = [(-.28, -.08, -75), (-.29, .0, -85), (-.29, -.09, -95), (-.28, .0, -105), (-.3, -.08, -115),
           (-.26, -.01, -125), (-.32, -.07, -135), (-.38, -.13, -145), (-.31, -.09, -155), (-.39, -.12, -165),
           (-.48, -.13, -175), (-.56, -.13, 175), (-.65, -.12, 175), (-.74, -.12, 175), (-.82, -.11, 175)]


def follow_like_nav2(route, blocked=0, seconds=40.):
    """Seconds until an ideal car has passed every direction change behind MPPI's path handler (Humble):
    cut there, drop the driven part, go on within .10 m / .45 rad."""
    route = [(x, y, math.radians(a)) for x, y, a in route]

    def cut(path):
        for i in range(1, len(path)-1):
            (ax, ay, _), (bx, by, _), (cx, cy, _) = path[i-1:i+2]
            if (bx-ax)*(cx-bx)+(by-ay)*(cy-by) < 0:
                return path[:i+1], path[i+1:]
        return path, []

    part, rest = cut(route)
    track, (x, y, yaw), v = Maneuver(R), (-.28, -.10, math.radians(-76)), 0.
    for i in range(int(seconds/.05)):
        k = min(range(len(part)), key=lambda j: math.dist(part[j][:2], (x, y)))
        part = part[k:]
        px, py, pyaw = part[-1]
        if rest and math.dist((px, py), (x, y)) <= .10 and abs(math.remainder(pyaw-yaw, math.tau)) <= .45:
            part, rest = cut(rest)
        if not rest:
            return i*.05
        step = track.step((x, y, yaw), [p[:2] for p in part], 0., i*.05, part[-1][2])
        wanted, bend = (step[0]*.1, step[1]) if step else (0., 0.)
        if wanted*blocked > 0 and i*.05 < 10.:
            wanted = 0.
        v += max(-.02, min(.02, wanted-v))
        yaw += v*bend*.05
        x, y = x+v*math.cos(yaw)*.05, y+v*math.sin(yaw)*.05
    return None


class TestManeuver(unittest.TestCase):
    def test_short_legs_are_turned_through(self):
        for blocked in (0, 1, -1):  # also when one side has no room for the first 10 s
            took = follow_like_nav2(SHUTTLE, blocked)
            self.assertIsNotNone(took, blocked)
            self.assertLess(took, 20., blocked)

    def test_goal_heading_is_not_chased(self):
        # Beside the last point only the position counts unless the heading blocks a direction change.
        self.assertIsNone(Maneuver(R).step((0., 0., 0.), [(.2, 0.)], 0., 0., 2.))
        self.assertIsNone(Maneuver(R).step((0., 0., 0.), [(.05, 0.)], 0., 0., .2))
        for end in (-3., -1., 1., 3.):
            gear, bend = Maneuver(R).step((0., 0., 0.), [(.05, 0.)], 0., 0., end)
            self.assertGreater(gear*bend*end, 0.)

    def test_reverse_arc_is_followed_without_changing_gear(self):
        # The turnaround of 2026-12-23: 0.36 m back on the tightest arc, a little off the path.
        arc = [(-R*math.sin(s/R), R-R*math.cos(s/R)) for s in (0., .09, .18, .27, .36)]
        for aside in (-.03, 0., .03):
            best, gears = drive(arc, (0., aside, 0.), -1)
            self.assertLess(best, .06)
            self.assertEqual(gears, {-1})

    def test_large_heading_error_turns_at_once(self):
        path = [(.1*i, 0.) for i in range(30)]
        best, gears = drive(path, (0., 0., 1.2), 1, seconds=20.)
        self.assertLess(best, .06)
        self.assertEqual(gears, {1})

    def test_open_road_is_left_to_the_controller(self):
        path = [(.1*i, 0.) for i in range(30)]
        track = Maneuver(R)
        self.assertIsNone(track.step((0., 0., .1), path, .3, 0.))
        # Only a lasting stall takes over, and the controller gets the car back once it drives again.
        self.assertIsNone(track.step((0., 0., .1), path, .01, 1.))
        self.assertIsNotNone(track.step((0., 0., .1), path, -.01, 1.5))
        self.assertIsNone(track.step((0., 0., .1), path, .3, 1.6))

    def test_curvature_never_exceeds_the_steering(self):
        path = [(.1*i, 0.) for i in range(30)]
        for k in range(-31, 32):
            step = Maneuver(R).step((.5, .2, k*.1), path, 0., 0.)
            if step:
                self.assertLessEqual(abs(step[1]), 1/R+1e-9)

    def test_no_path_no_motion(self):
        for pose, path in ((None, [(0., 0.), (1., 0.)]), ((0., 0., 0.), []), ((0., 0., 0.), [(0., 0.)]),
                           ((0., 0., 0.), [(0., 0.), (0., 0.)])):
            self.assertIsNone(Maneuver(R).step(pose, path, 0., 0.))


if __name__ == '__main__':
    unittest.main()
