"""Malformed navigation state must stop requests without killing the adapter."""
import json
import time
import unittest
from unittest.mock import Mock, patch
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from navigation_bringup.velocity_adapter import VelocityAdapter

class StatusValidation(unittest.TestCase):
    @classmethod
    def setUpClass(cls):rclpy.init()
    @classmethod
    def tearDownClass(cls):rclpy.shutdown()
    def test_malformed_state_rejected(self):
        node=VelocityAdapter()
        try:
            good=dict(allow_motion=True,fault=False,stamp_ns=node.get_clock().now().nanoseconds)
            for bad in [None,[],{'allow_motion':True},dict(good,stamp_ns=float('inf')),
                        dict(good,stamp_ns=True),dict(good,stamp_ns='1'),dict(good,fault='false'),
                        dict(good,stamp_ns=1),dict(good,allow_motion=1)]:
                node.on_state(String(data=json.dumps(bad)))
                self.assertIsNone(node.status)
            node.on_state(String(data=json.dumps(good)))
            self.assertIsNotNone(node.status)
        finally:node.destroy_node()

    def test_expired_zero_during_initial_planning_does_not_disarm_guard(self):
        node=VelocityAdapter()
        try:
            node.pub=Mock()
            node.count_publishers=Mock(return_value=1)
            def allow():
                node.on_state(String(data=json.dumps(dict(
                    allow_motion=True,fault=False,stamp_ns=node.get_clock().now().nanoseconds))))
            with patch('navigation_bringup.velocity_adapter.time.monotonic') as clock:
                clock.return_value=1.
                allow()
                node.on_command(Twist())
                clock.return_value=1.3
                allow()
                node.tick()
                request=node.pub.publish.call_args.args[0]
                self.assertGreater(request.header.stamp.sec,0)
                self.assertEqual(request.twist.linear.x,0.)
                cmd=Twist()
                cmd.linear.x=.1
                node.on_command(cmd)
                clock.return_value=1.6
                allow()
                node.tick()
                request=node.pub.publish.call_args.args[0]
                self.assertEqual(request.header.stamp.sec,0)
                self.assertEqual(request.twist.linear.x,0.)
        finally:
            node.destroy_node()


class ControllerGap(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        from rclpy.parameter import Parameter
        self.node = VelocityAdapter(parameter_overrides=[Parameter(k, value=v) for k, v in dict(
            command_loss_s=.5, base_frame='base_link', output_topic='/navigation/cmd_vel_request').items()])
        self.addCleanup(self.node.destroy_node)
        self.node.pub = Mock()
        self.node.count_publishers = Mock(return_value=1)
        self.state()
        self.move(.1)

    def state(self, **changes):
        data = dict(task='goal', ready=True, active=True, armed_epoch=12, allow_motion=True,
                    fault=False, stamp_ns=self.node.get_clock().now().nanoseconds)
        data.update(changes)
        self.node.on_state(String(data=json.dumps(data)))

    def move(self, v):
        command = Twist()
        command.linear.x = v
        command.angular.z = v
        self.node.on_command(command)

    def sample(self, speed, valid=True):
        self.node.tick()
        msg = self.node.pub.publish.call_args.args[0]
        self.assertEqual((msg.twist.linear.x, msg.twist.angular.z), (speed, speed))
        self.assertEqual(msg.header.stamp.sec > 0, valid)
        return msg

    def test_short_gap_only_sends_zeros_then_uses_new_command(self):
        stamp = self.sample(.1).header.stamp
        self.node.command_at -= .25
        self.state()
        self.sample(0.)
        self.assertEqual(self.node.command.header.stamp, stamp)
        self.node.command_at -= .1
        self.sample(0.)
        self.move(.06)
        self.sample(.06)

    def test_late_command_cannot_mask_loss(self):
        self.node.command_at -= .51
        self.move(.08)
        self.sample(0., False)

    def test_status_gap(self):
        self.node.command_at -= .32
        self.node.status_at -= .32
        self.sample(0., False)

    def test_lost_publisher(self):
        self.node.command_at -= .25
        self.node.count_publishers.side_effect = lambda topic: int(topic == '/navigation/state')
        self.sample(0., False)

    def test_cancel_drops_cached_motion(self):
        self.node.command_at -= .25
        self.state(active=False, allow_motion=False)
        self.sample(0.)
        self.state()
        self.sample(0.)

    def test_fault_wins(self):
        self.node.command_at -= .25
        self.state(fault=True)
        self.sample(0., False)

    def test_replaced_epoch(self):
        self.node.command_at -= .25
        self.state(armed_epoch=13)
        self.move(.09)
        self.sample(0., False)

    def test_guard_stays_armed_only_for_bounded_zero_gap(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from motion_guard.node import MotionGuard
        from roscar_interfaces.srv import AuthorizeMotion
        from rclpy.parameter import Parameter
        with TemporaryDirectory() as tmp:
            guard = MotionGuard(parameter_overrides=[Parameter(k, value=v) for k, v in dict(
                motion_enabled=True, radar_required=False, geometry_confirmed=True, mount_calibrated=True,
                stopping_model_confirmed=True, emergency_kws_required=False, request_timeout_s=.5,
                estop_latch_path=str(Path(tmp)/'estop.json')).items()])
            try:
                guard.authority.select_mode('EXTERNAL')
                guard.clear_requests()
                guard.count_publishers = lambda _: 1
                guard.publish = Mock()
                self.state(allow_motion=False)
                guard.on_external(self.sample(0.))
                self.assertTrue(guard._arm(AuthorizeMotion.Response()).success)
                self.state(armed_epoch=guard.authority.epoch)
                for v in (.1, .06):
                    self.move(v)
                    guard.on_external(self.sample(v))
                    guard.tick()
                    guard.publish.assert_called_with(v, v)
                    self.node.command_at -= .27
                    guard.on_external(self.sample(0.))
                    guard.tick()
                    guard.publish.assert_called_with(0., 0.)
                    self.assertTrue(guard.authority.armed)
                self.node.command_at -= .25
                guard.on_external(self.sample(0., False))
                guard.publish.assert_called_with(0., 0.)
                self.assertEqual(guard.authority.state, 'FAULT')
                self.move(.1)
                self.sample(0., False)
            finally:
                guard.destroy_node()


class PivotOnlyAwayFromGoal(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_goal_heading_is_not_chased(self):
        """Beside a direction change the car turns to its heading; beside the goal it does not."""
        from rclpy.parameter import Parameter
        node = VelocityAdapter(parameter_overrides=[Parameter(k, value=v) for k, v in dict(
            mppi_forward=.5, max_reverse_mps=.3, half_x=.22, half_y=.16, min_turn_radius_m=.5,
            command_loss_s=.5, hold_on_gap=True, base_frame='base_link',
            output_topic='/navigation/cmd_vel_request').items()])
        self.addCleanup(node.destroy_node)
        node.preview = Mock()
        node.preview.limits.return_value = .1, .08, False
        node.preview.arc_limit.return_value = .5
        node.preview.view = (0., 0., 0.), [(.05, 0.)], 2.
        node.allowed_since = time.monotonic()
        for left, turns in ((9., True), (.3, False), (None, False)):
            node.status = dict(distance_remaining=left)
            v, w = node.dynamic(0., 0.)
            self.assertEqual(v > 0. and w > 0., turns, left)


class HoldOnGap(ControllerGap):
    """The demo's settings: gaps stand still under the same authorization; only real faults latch."""

    def setUp(self):
        from rclpy.parameter import Parameter
        super().setUp()
        self.node.destroy_node()
        self.node = VelocityAdapter(parameter_overrides=[Parameter(k, value=v) for k, v in dict(
            hold_on_gap=True, command_loss_s=.5, base_frame='base_link',
            output_topic='/navigation/cmd_vel_request').items()])
        self.addCleanup(self.node.destroy_node)
        self.node.pub = Mock()
        self.node.count_publishers = Mock(return_value=1)
        self.state()
        self.move(.1)

    def test_late_command_cannot_mask_loss(self):
        self.node.command_at -= .51
        self.sample(0.)
        self.move(.08)
        self.sample(.08)

    def test_status_gap(self):
        self.node.status_at -= .32
        self.sample(0.)
        self.state()
        self.move(.07)
        self.sample(.07)

    def test_lost_publisher(self):
        self.node.count_publishers.side_effect = lambda topic: int(topic == '/navigation/state')
        self.sample(0.)

    def test_replaced_epoch(self):
        self.state(armed_epoch=13)
        self.sample(0.)  # Never the command from the previous authorization.
        self.move(.09)
        self.sample(.09)

    def test_planner_slower_than_two_seconds(self):
        """2026-12-23 17:52: a retry planned for 2.07 s and the car latched request_timestamp."""
        self.state(allow_motion=False)
        self.state()
        self.node.allowed_since -= 3.
        self.node.command_at -= 3.
        self.sample(0.)
        self.move(.1)
        self.sample(.1)

    def test_back_off_is_slow_bounded_and_only_for_an_armed_goal(self):
        self.sample(.1)
        self.state(allow_motion=False, escape=[-.08, .1])
        self.sample(0.)  # max_reverse_mps is 0: no reversing at all
        self.node.max_reverse_mps = .08
        def out(**changes):
            self.state(**dict(dict(allow_motion=False, escape=[-.08, .1]), **changes))
            self.node.tick()
            t = self.node.pub.publish.call_args.args[0].twist
            return t.linear.x, t.angular.z
        self.assertEqual(out(), (-.08, .1))
        self.assertEqual(out(escape=[.08, 0.]), (.08, 0.))
        for bad in (dict(escape=[-.2, 0.]), dict(escape=[0., .1]), dict(escape=[float('nan'), 0.]), dict(escape='x'),
                    dict(escape=None), dict(active=False), dict(ready=False), dict(armed_epoch=None)):
            self.assertEqual(out(**bad), (0., 0.), bad)
        out()
        self.node.status_at -= .32
        self.sample(0.)

    def test_guard_stays_armed_only_for_bounded_zero_gap(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from motion_guard.node import MotionGuard
        from roscar_interfaces.srv import AuthorizeMotion
        from rclpy.parameter import Parameter
        from std_srvs.srv import Trigger
        with TemporaryDirectory() as tmp:
            guard = MotionGuard(parameter_overrides=[Parameter(k, value=v) for k, v in dict(
                auto_resume=True, motion_enabled=True, radar_required=False, geometry_confirmed=True,
                mount_calibrated=True, stopping_model_confirmed=True, emergency_kws_required=False,
                request_timeout_s=.5, estop_latch_path=str(Path(tmp)/'estop.json')).items()])
            try:
                counts = {}
                guard.count_publishers = lambda topic: counts.get(topic, 1)
                guard.publish = Mock()

                def arm():
                    guard.authority.select_mode('EXTERNAL')
                    guard.clear_requests()
                    self.state(allow_motion=False)
                    guard.on_external(self.sample(0.))
                    self.assertTrue(guard._arm(AuthorizeMotion.Response()).success)
                    self.state(armed_epoch=guard.authority.epoch)
                    return guard.authority.epoch

                def drive(epoch):
                    self.move(.1)
                    guard.on_external(self.sample(.1))
                    guard.tick()
                    guard.publish.assert_called_with(.1, .1)
                    self.assertEqual((guard.authority.state, guard.authority.epoch), ('ARMED_MANUAL', epoch))

                def held(epoch):
                    guard.tick()
                    guard.publish.assert_called_with(0., 0.)
                    self.assertEqual((guard.authority.state, guard.authority.epoch), ('ARMED_MANUAL', epoch))

                epoch = arm()
                drive(epoch)
                guard.received['request'] -= 60.  # a long silence
                held(epoch)
                drive(epoch)
                late = self.sample(.1)
                late.header.stamp.sec -= 2
                guard.on_external(late)
                guard.publish.assert_called_with(0., 0.)
                held(epoch)
                drive(epoch)
                counts['/chassis/cmd_vel'] = 0
                held(epoch)
                counts.clear()
                drive(epoch)
                # A navigator fault, a second driver of the chassis, B and ESTOP all end it.
                self.state(fault=True)
                guard.on_external(self.sample(0., False))
                self.assertEqual(guard.authority.state, 'FAULT')
                guard.authority.reset_fault(True)
                drive(arm())
                counts['/cmd_vel'] = 2
                guard.tick()
                self.assertEqual(guard.authority.state, 'FAULT')
                counts.clear()
                guard.authority.reset_fault(True)
                drive(arm())
                guard.stop_service(None, Trigger.Response())
                self.move(.1)
                guard.on_external(self.sample(.1))
                guard.tick()
                guard.publish.assert_called_with(0., 0.)
                self.assertEqual(guard.authority.state, 'DISARMED')
                drive(arm())
                guard.estop_service(None, Trigger.Response())
                guard.on_external(self.sample(.1))
                guard.tick()
                guard.publish.assert_called_with(0., 0.)
                self.assertEqual(guard.authority.state, 'ESTOP')
            finally:
                guard.destroy_node()


class GearCache(unittest.TestCase):
    def test_shift_does_not_refresh_or_reaccelerate_a_cached_command(self):
        from rclpy.parameter import Parameter
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = VelocityAdapter(parameter_overrides=[
            Parameter('nav_gears', value=True),
            Parameter('output_topic', value='/navigation/cmd_vel_request')])
        self.addCleanup(node.destroy_node)
        node.count_publishers = Mock(return_value=1)

        def state(epoch):
            node.on_state(String(data=json.dumps(dict(task='goal', active=epoch is not None, ready=True,
                armed_epoch=epoch, allow_motion=epoch is not None, fault=False,
                stamp_ns=node.get_clock().now().nanoseconds))))

        def shift():
            node.shift(String(data=json.dumps(dict(epoch=44, stamp_ns=node.get_clock().now().nanoseconds))))

        state(44)
        shift()
        self.assertEqual(node.gear, 2)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = .5, .25
        node.on_command(cmd)
        node.command.twist = cmd
        before = node.command.header.stamp
        shift()
        self.assertEqual(node.gear, 0)
        self.assertEqual(node.command.twist.linear.x, .1)
        self.assertEqual(node.command.twist.angular.z, .05)
        shift()
        self.assertEqual(node.command.twist.linear.x, .1)
        self.assertEqual(node.command.header.stamp, before)
        shift()
        shift()
        state(None)
        state(44)
        self.assertEqual(node.gear, 0)
        self.assertIsNone(node.command)
        state(None)
        state(45)
        self.assertEqual(node.gear, 1)
