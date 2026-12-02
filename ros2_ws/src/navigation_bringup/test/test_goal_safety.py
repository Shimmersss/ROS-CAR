"""Regression checks for goal authorization and independent localization freshness."""

import json
import unittest
from unittest.mock import Mock

import rclpy
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Header, String

from navigation_bringup.goal_navigator import GoalNavigator


class GoalSafety(unittest.TestCase):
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
