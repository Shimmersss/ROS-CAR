import math
from types import SimpleNamespace
import unittest
from motion_guard.safety import obstacle_pause, SafetyConfig, clearance, directional_bounds, stopping_distance


def scan(value=3.):
    return SimpleNamespace(angle_min=-math.pi,angle_increment=math.pi/180,
                           angle_max=math.pi-math.pi/180,range_min=.15,range_max=15.,ranges=[value]*360)


class SafetyTest(unittest.TestCase):
    def test_mapping_near_obstacle_only_allows_stationary_handoff(self):
        s = scan()
        s.ranges[90] = .29
        def check(v=0., directions=(), enabled=True):
            return clearance(s, (0, 0, 0), v, 0., SafetyConfig(),
                             active_directions=directions, mapping_zero_handoff=enabled)
        self.assertEqual(check(), (True, 'stationary_near_obstacle'))
        for result in (check(enabled=False), check(directions=None), check(.1), check(-.1),
                       check(directions={1}), check(directions={-1})):
            self.assertEqual(result, (False, 'obstacle_in_stopping_envelope'))
        s.ranges[-1] = math.nan
        self.assertEqual(check(), (False, 'unknown_scan_return'))

    def test_clear(self):
        self.assertTrue(clearance(scan(),(0,0,0),.15,.5,SafetyConfig())[0])
        self.assertTrue(clearance(scan(),(0,0,0),-.15,0.,SafetyConfig())[0])

    def test_all_sides_and_stopped_request(self):
        for i in (0,90,180,270):
            s=scan();s.ranges[i]=.4
            for v,w in ((.15,0.),(0.,.5),(0.,0.)):
                self.assertFalse(clearance(s,(0,0,0),v,w,SafetyConfig())[0])

    def test_ignore_near_returns_keeps_scan_validation(self):
        obstacle = scan()
        obstacle.ranges[180] = .4
        config = SafetyConfig()
        self.assertEqual(clearance(obstacle, (0, 0, 0), 0., 0., config),
                         (False, 'obstacle_in_stopping_envelope'))
        self.assertEqual(clearance(obstacle, (0, 0, 0), 0., 0., config,
                                   ignore_near_returns=True),
                         (True, 'near_returns_ignored'))
        obstacle.ranges[269] = math.nan
        self.assertEqual(clearance(obstacle, (0, 0, 0), 0., 0., config,
                                   ignore_near_returns=True),
                         (False, 'unknown_scan_return'))

    def test_directional_parks_and_leaves_a_rear_wall_forward(self):
        config = SafetyConfig(width_m=.5, margin_m=.05, max_reverse_mps=.1, reaction_s=.86,
                              deceleration_mps2=.5)
        rear = scan(); rear.ranges[0] = .50
        self.assertTrue(clearance(rear, (0,0,0), 0.,0.,config,active_directions=set())[0])
        self.assertTrue(clearance(rear, (0,0,0), .15,0.,config,active_directions=set())[0])
        for active in (set(), {1}):
            self.assertEqual(clearance(rear, (0,0,0), -.10,0.,config,active_directions=active),
                             (False,'requested_direction_blocked'))
        for request in (0., .15):
            self.assertEqual(clearance(rear, (0,0,0), request,0.,config,active_directions={-1}),
                             (False,'obstacle_in_stopping_envelope'))

    def test_directional_waits_for_previous_motion(self):
        self.assertEqual(clearance(scan(), (0,0,0), .15,0.,SafetyConfig(),active_directions={-1}),
                         (False,'direction_change_wait'))

    def test_ackermann_bound_lets_vehicle_leave_near_obstacle(self):
        config = SafetyConfig(width_m=.5, margin_m=.05, max_reverse_mps=.1, reaction_s=.86,
                              deceleration_mps2=.5)
        geometry = dict(min_turn_radius_m=.35, rear_axle_x_m=-.07)
        for travel_sign, obstacle_index in ((1,0), (-1,180)):
            with self.subTest(direction=travel_sign):
                obstacle = scan(); obstacle.ranges[obstacle_index] = .40
                old = clearance(obstacle, (0,0,0), travel_sign*.10,0.,config,active_directions=set())
                self.assertEqual(old, (False,'requested_direction_blocked'))
                self.assertTrue(clearance(obstacle, (0,0,0), travel_sign*.10,0.,config,active_directions=set(),
                                          **geometry)[0])
                self.assertEqual(clearance(obstacle, (0,0,0), -travel_sign*.10,0.,config,active_directions=set(),
                                          **geometry), (False,'requested_direction_blocked'))
                self.assertEqual(clearance(obstacle, (0,0,0), travel_sign*.10,0.,config,
                                          active_directions={-travel_sign}, **geometry),
                                 (False,'obstacle_in_stopping_envelope'))

    def test_ackermann_bounds_cover_tight_turn_corners_at_rear_axle_offset(self):
        config = SafetyConfig(length_m=.50,width_m=.50,margin_m=.05,max_reverse_mps=.1,
                              reaction_s=.86,deceleration_mps2=.5)
        axle, radius = -.07, .35
        for direction in (1,-1):
            travel = stopping_distance(config.max_linear_mps if direction > 0 else config.max_reverse_mps, config)
            left, right, side = directional_bounds(config,direction,math.radians(1),
                                                   min_turn_radius_m=radius,rear_axle_x_m=axle)
            for steering in (-1,1):
                for i in range(101):
                    angle = i*travel/(100*radius)
                    x = axle+direction*radius*math.sin(angle)
                    y = steering*radius*(1.-math.cos(angle))
                    yaw = direction*steering*angle
                    for corner_x in (-.30-axle,.30-axle):
                        for corner_y in (-.30,.30):
                            px = x+corner_x*math.cos(yaw)-corner_y*math.sin(yaw)
                            py = y+corner_x*math.sin(yaw)+corner_y*math.cos(yaw)
                            self.assertTrue(left <= px <= right and abs(py) <= side)
        self.assertEqual(clearance(scan(), (0,0,0), -.10,0.,SafetyConfig(),active_directions={1}),
                         (False,'direction_change_wait'))

    def test_directional_keeps_static_and_corner_clearance(self):
        config = SafetyConfig(width_m=.5, margin_m=.05, max_reverse_mps=.1, reaction_s=.86,
                              deceleration_mps2=.5)
        near_side = scan(); near_side.ranges[90] = .31
        far_side = scan(); far_side.ranges[90] = .48
        self.assertEqual(clearance(near_side, (0,0,0), 0.,0.,config,active_directions=set()),
                         (False,'obstacle_in_stopping_envelope'))
        self.assertTrue(clearance(far_side, (0,0,0), 0.,0.,config,active_directions=set())[0])
        self.assertEqual(clearance(far_side, (0,0,0), .15,.3,config,active_directions=set()),
                         (False,'requested_direction_blocked'))

    def test_directional_block_does_not_hide_invalid_returns(self):
        s = scan(); s.ranges[0] = .5; s.ranges[100] = math.nan
        self.assertEqual(clearance(s, (0,0,0), -.1,0.,SafetyConfig(),active_directions=set()),
                         (False,'unknown_scan_return'))

    def test_unknown_and_infinite_contract(self):
        for v in (math.nan,-math.inf,0.,16.,math.inf):
            s=scan();s.ranges[180]=v
            self.assertFalse(clearance(s,(0,0,0),.1,0.,SafetyConfig())[0])
        self.assertTrue(clearance(scan(math.inf),(0,0,0),0,0,SafetyConfig(allow_infinite_clear=True))[0])

    def test_bad_geometry(self):
        for key,value in (('angle_increment',0.),('range_max',math.nan),('angle_max',0.)):
            s=scan();setattr(s,key,value)
            self.assertFalse(clearance(s,(0,0,0),0,0,SafetyConfig())[0])

    def test_mount_translation_rotation(self):
        s=scan();s.ranges[180]=1.
        self.assertTrue(clearance(s,(0,0,0),0,0,SafetyConfig())[0])
        self.assertFalse(clearance(s,(1,0,math.pi),0,0,SafetyConfig())[0])

    def test_sensor_blind_zone(self):
        s=scan();s.range_min=.3
        self.assertEqual(clearance(s,(0,0,0),.1,0,SafetyConfig())[:2],
                         (False,'sensor_blind_zone_outside_body'))
        self.assertFalse(clearance(scan(),(0,.1,0),.1,0,SafetyConfig())[0])
        self.assertTrue(clearance(scan(),(.05,0,0),.1,0,SafetyConfig())[0])

    def test_obstacle_pause_ends_on_first_clear_check(self):
        for reason in ('obstacle_in_stopping_envelope', 'requested_direction_blocked'):
            self.assertTrue(obstacle_pause(True, True, False, reason))
            self.assertFalse(obstacle_pause(True, True, True, 'clear'))
            self.assertFalse(obstacle_pause(False, True, False, reason))
            self.assertFalse(obstacle_pause(True, False, False, reason))

    def test_obstacle_pause_never_covers_other_failures(self):
        for reason in ('scan_timeout', 'scan_timestamp', 'wheel_feedback_stale', 'unknown_scan_return',
                       'request_timeout', 'emergency_channel_unhealthy', 'direction_change_wait'):
            self.assertFalse(obstacle_pause(True, True, False, reason))

    def test_configuration(self):
        for kwargs in ({'length_m':0.},{'deceleration_mps2':math.nan},{'request_timeout_s':-1.},
                       {'max_linear_mps':2.},{'max_reverse_mps':2.}):
            with self.assertRaises(ValueError): SafetyConfig(**kwargs)

if __name__=='__main__':unittest.main()
