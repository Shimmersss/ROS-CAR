"""Regression checks for goal authorization and independent localization freshness."""

import json
import unittest
from unittest.mock import Mock

import rclpy
from rclpy.parameter import Parameter
from rclpy.duration import Duration
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped
from action_msgs.msg import GoalStatus
from nav_msgs.msg import Odometry
from std_msgs.msg import Header, String

from navigation_bringup.goal_navigator import GoalNavigator
from navigation_bringup.velocity_adapter import VelocityAdapter


class GoalFixture(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = GoalNavigator(parameter_overrides=[
            Parameter('localization_health_timeout_s', value=1.25),
        ])
        self.addCleanup(self.node.destroy_node)
        self.node.count_publishers = Mock(return_value=1)
        self.node.client.server_is_ready = Mock(return_value=True)
        self.node.client.send_goal_async = Mock()
        self.goal = PoseStamped()
        self.goal.header.frame_id = 'map'
        self.goal.pose.position.x = 2.
        self.goal.pose.orientation.w = 1.
        self.feed_live_transforms()
        self.guard_epoch(42)

    def feed_live_transforms(self):
        stamp = self.node.get_clock().now().to_msg()
        odom = Odometry(header=Header(stamp=stamp, frame_id='odom'), child_frame_id='base_footprint')
        self.node.on_odom(odom)
        tf = TransformStamped(header=Header(stamp=stamp, frame_id='map'), child_frame_id='base_footprint')
        tf.transform.rotation.w = 1.
        self.node.buffer.set_transform(tf, 'fixture')

    def register(self):
        self.node.localization.update(Header(stamp=self.node.get_clock().now().to_msg(), frame_id='map'))

    def guard_epoch(self, epoch):
        # The intermediate disarmed state can be missed by a depth-one subscription.
        self.node.on_guard(String(data=json.dumps(dict(
            authority_state='ARMED_MANUAL', command_mode='EXTERNAL', authority_epoch=epoch))))


class GoalSafety(GoalFixture):
    def test_odometry_budget_does_not_relax_tf(self):
        self.register()
        now = self.node.get_clock().now()
        old = (now - Duration(seconds=.7)).to_msg()
        self.node.odom.header.stamp = old
        self.node.odom_at -= .7
        self.node.check_inputs()
        tf = TransformStamped(header=Header(stamp=old, frame_id='map'), child_frame_id='base_footprint')
        tf.transform.rotation.w = 1.
        self.node.buffer.lookup_transform = Mock(return_value=tf)
        with self.assertRaisesRegex(ValueError, 'localization_tf_stale'):
            self.node.check_inputs()

    def test_lost_odometry_still_cancels_goal(self):
        self.register()
        self.node.on_goal(self.goal)
        self.node.goal_handle = Mock()
        self.node.odom_at -= 1.1
        self.node.tick()
        self.node.goal_handle.cancel_goal_async.assert_called_once()
        self.assertEqual(self.node.reason, 'odometry_stale_or_frame_mismatch')

    def test_registration_failure_survives_runtime_cancel(self):
        self.register()
        self.node.on_goal(self.goal)
        adapter = VelocityAdapter()
        self.addCleanup(adapter.destroy_node)
        adapter.count_publishers = Mock(return_value=1)
        adapter.pub = Mock()
        self.node.pub = Mock()
        self.node.localization.update(Header(frame_id='map'))
        self.node.tick()
        self.assertTrue(self.node.fault)
        adapter.on_state(self.node.pub.publish.call_args.args[0])
        adapter.tick()
        stop = adapter.pub.publish.call_args.args[0]
        self.assertEqual(stop.header.stamp, Header().stamp)
        self.assertEqual((stop.twist.linear.x, stop.twist.angular.z), (0., 0.))
        self.node.cancel_service(None, Mock())
        self.assertEqual(self.node.reason, 'operator_cancel')
        self.assertEqual(self.node.last_failure['reason'], 'localization_registration_unavailable')
        self.assertEqual(self.node.last_failure['epoch'], 42)
        self.assertFalse(self.node.active)

    def test_epoch_change_discards_queued_goal(self):
        self.register()
        self.node.on_goal(self.goal)
        self.assertTrue(self.node.active)
        self.guard_epoch(43)
        self.node.tick()
        self.assertIsNone(self.node.requested)
        self.assertEqual(self.node.reason, 'motion_guard_authority_lost')
        self.node.client.send_goal_async.assert_not_called()

    def test_pending_acceptance_is_cancelled_after_epoch_change(self):
        self.register()
        self.node.on_goal(self.goal)
        self.node.tick()
        pending = self.node.pending
        pending.result.return_value.accepted = True
        self.guard_epoch(43)
        self.node.accepted(pending)
        pending.result.return_value.cancel_goal_async.assert_called_once()
        self.assertFalse(self.node.active)

    def test_running_goal_cancelled_after_epoch_change(self):
        self.register()
        self.node.on_goal(self.goal)
        self.node.goal_handle = Mock()
        self.guard_epoch(42)
        self.node.goal_handle.cancel_goal_async.assert_not_called()
        self.guard_epoch(43)
        self.node.goal_handle.cancel_goal_async.assert_called_once()
        self.assertFalse(self.node.active)

    def test_guard_state_gap_within_timeout_keeps_goal(self):
        self.register()
        self.node.on_goal(self.goal)
        self.node.goal_handle = Mock()
        self.node.guard_at -= .6  # a few lost 20 Hz state messages
        self.node.check_goal_authority()
        self.assertTrue(self.node.active)
        self.node.guard_at -= .5  # beyond the 1 s default: authority is treated as lost
        self.node.check_goal_authority()
        self.node.goal_handle.cancel_goal_async.assert_called_once()
        self.assertEqual(self.node.reason, 'motion_guard_authority_lost')

    def test_fresh_tf_and_scans_cannot_substitute_for_registration(self):
        self.node.on_goal(self.goal)
        self.assertFalse(self.node.active)
        self.assertIn('localization_registration_unavailable', self.node.reason)
        self.register()
        self.node.on_goal(self.goal)
        self.assertTrue(self.node.active)
        self.node.goal_handle = Mock()
        self.node.localization.update(Header(frame_id='map'))  # The newest registration failed.
        self.feed_live_transforms()
        self.node.tick()
        self.node.goal_handle.cancel_goal_async.assert_called_once()
        self.assertEqual(self.node.reason, 'localization_registration_unavailable')

    def test_republished_old_registration_still_expires(self):
        self.register()
        self.node.on_goal(self.goal)
        self.assertTrue(self.node.active)
        self.node.localization.observed_ns -= 2_000_000_000
        self.feed_live_transforms()
        self.node.tick()
        self.assertFalse(self.node.active)
        self.assertEqual(self.node.reason, 'localization_registration_unavailable')


class ClickSafety(GoalFixture):
    def setUp(self):
        self.node = GoalNavigator(parameter_overrides=[
            Parameter('accept_clicked_point', value=True),
            Parameter('localization_health_timeout_s', value=1.25)])
        self.addCleanup(self.node.destroy_node)
        self.node.count_publishers = Mock(return_value=1)
        self.node.client.server_is_ready = Mock(return_value=True)
        self.node.client.send_goal_async = Mock()
        self.feed_live_transforms()
        self.register()
        self.guard_epoch(42)
        self.node.tick()

    def click(self):
        m = PointStamped(header=Header(frame_id='map', stamp=self.node.get_clock().now().to_msg()))
        m.point.y = 2.
        return m

    def test_map_point_sets_heading_and_reuses_navigation_action(self):
        m = self.click()
        self.node.on_click(m, 42)
        self.node.tick()
        req = self.node.client.send_goal_async.call_args.args[0]
        self.assertEqual(req.pose.header.frame_id, 'map')
        self.assertEqual(req.pose.pose.position.y, 2.)
        self.assertAlmostEqual(req.pose.pose.orientation.z, .5**.5)
        self.assertAlmostEqual(req.pose.pose.orientation.w, .5**.5)
        self.node.on_click(m, 42)
        self.assertIsNone(self.node.requested)

    def test_wrong_frame_or_bad_point_does_not_start(self):
        for frame, y in [('odom', 1.), ('map', float('nan')), ('map', 1001.), ('map', 0.)]:
            m = self.click()
            m.header.frame_id, m.point.y = frame, y
            self.node.on_click(m, 42)
            self.assertFalse(self.node.active)

    def test_no_history_on_rearm(self):
        from rclpy.qos import DurabilityPolicy
        self.assertEqual(self.node.click_subscription.qos_profile.durability, DurabilityPolicy.VOLATILE)
        m = self.click()
        self.guard_epoch(43)
        self.node.tick()
        self.node.on_click(m, 43)
        self.node.on_click(self.click(), 42)
        self.assertFalse(self.node.active)
        self.node.on_guard(String(data='{}'))
        self.node.tick()
        self.assertIsNone(self.node.click_subscription)

    def test_stale_and_future_rejected(self):
        for offset in (-5, 5):
            m = self.click()
            m.header.stamp.sec += offset
            self.node.on_click(m, 42)
            self.assertFalse(self.node.active)

    def test_lost_registration_and_fault_rejected(self):
        self.node.localization = Mock()
        self.node.localization.check.side_effect = ValueError('lost')
        self.node.on_click(self.click(), 42)
        self.assertFalse(self.node.active)
        self.node.localization.check.side_effect = None
        self.node.fault = True
        self.node.on_click(self.click(), 42)
        self.assertFalse(self.node.active)


class BlockedGoal(GoalSafety):
    """blocked_wait_s keeps a blocked goal; the inherited authority and localization checks still hold."""

    def setUp(self):
        super().setUp()
        self.node.destroy_node()
        self.node = GoalNavigator(parameter_overrides=[
            Parameter('localization_health_timeout_s', value=1.25), Parameter('blocked_wait_s', value=120.)])
        self.node.count_publishers = Mock(return_value=1)
        self.node.client.server_is_ready = Mock(return_value=True)
        self.node.client.send_goal_async = Mock()
        self.feed_live_transforms()
        self.guard_epoch(42)

    def start(self):
        self.register()
        self.node.on_goal(self.goal)
        self.node.tick()
        self.node.pending, self.node.goal_handle = None, Mock()

    def abort(self):
        self.node.finished(Mock(result=Mock(return_value=Mock(status=GoalStatus.STATUS_ABORTED))))

    def fresh_tick(self):
        self.feed_live_transforms()
        self.register()
        self.node.tick()

    def test_aborts_are_retried_under_the_same_epoch(self):
        self.start()
        for count in range(2, 6):  # beyond the two maneuver retries
            self.abort()
            self.assertEqual(self.node.reason, 'waiting_for_clear_path')
            self.assertTrue(self.node.active)
            self.node.retry_at = 0.
            self.fresh_tick()
            self.assertEqual(self.node.client.send_goal_async.call_count, count)
            self.node.pending, self.node.goal_handle = None, Mock()

    def test_retry_allows_first_accepted_tick_without_raw_command_history(self):
        self.start()
        self.abort()
        self.node.pub = Mock()
        self.fresh_tick()
        self.assertFalse(json.loads(self.node.pub.publish.call_args.args[0].data)['allow_motion'])
        self.node.retry_at = 0.
        self.fresh_tick()
        self.assertFalse(json.loads(self.node.pub.publish.call_args.args[0].data)['allow_motion'])
        self.node.pending, self.node.goal_handle = None, Mock()
        self.fresh_tick()
        self.assertTrue(json.loads(self.node.pub.publish.call_args.args[0].data)['allow_motion'])

    def test_wait_is_bounded_and_ends_without_a_fault(self):
        self.start()
        self.abort()
        self.node.blocked_since -= 121.
        self.fresh_tick()
        self.assertFalse(self.node.active)
        self.assertFalse(self.node.fault)
        self.assertEqual(self.node.reason, 'goal_failed:path_blocked')
        self.assertIsNone(self.node.requested)

    def test_guard_pause_counts_and_progress_clears_it(self):
        self.start()
        self.node.guard['obstacle_waiting'] = True
        self.fresh_tick()
        self.assertIsNotNone(self.node.blocked_since)
        self.node.guard['obstacle_waiting'] = False
        self.node.blocked_xy = (1., 0.)  # the vehicle has moved since
        self.fresh_tick()
        self.assertIsNone(self.node.blocked_since)
        self.assertTrue(self.node.active)

    def test_lost_authority_is_never_retried(self):
        self.start()
        self.guard_epoch(43)
        self.abort()
        self.assertFalse(self.node.active)
        self.assertTrue(self.node.fault)
        self.assertIsNone(self.node.requested)
