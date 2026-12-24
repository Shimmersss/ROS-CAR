"""Regression checks for goal authorization and independent localization freshness."""

import json
import math
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock

import rclpy
from rclpy.parameter import Parameter
from rclpy.duration import Duration
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped
from action_msgs.msg import GoalStatus
from nav_msgs.msg import OccupancyGrid, Odometry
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


class RememberedPose(GoalFixture):
    def test_records_only_a_confirmed_fresh_localization(self):
        from navigation_bringup import last_pose
        folder = Path(tempfile.mkdtemp())
        grid, cloud, path = folder/'m.yaml', folder/'m.pcd', folder/'last_pose.json'
        grid.write_text('g'); cloud.write_text('c')
        self.node.destroy_node()
        self.node = GoalNavigator(parameter_overrides=[Parameter(k, value=v) for k, v in dict(
            localization_health_timeout_s=1.25, runtime_state_topic='/robot/state', last_pose_file=str(path),
            map_file=str(grid), cloud_file=str(cloud)).items()])
        self.addCleanup(self.node.destroy_node)
        self.node.count_publishers = Mock(return_value=1)
        self.node.client.server_is_ready = Mock(return_value=True)
        self.feed_live_transforms()

        def runtime(**values):
            self.node.on_runtime(String(data=json.dumps(dict(dict(
                module='NAVIGATION', phase='IDLE', mapping=False, localization_required=False), **values))))
            self.node.record_pose()

        runtime()  # inputs without registration
        self.assertFalse(path.exists())
        self.register()
        for refused in (dict(localization_required=True), dict(mapping=True), dict(phase='RELOCALIZING'),
                        dict(module=None)):
            runtime(**refused)
            self.assertFalse(path.exists(), refused)
        runtime()
        self.assertEqual(last_pose.load(path, last_pose.map_key(grid, cloud))[0], (0., 0., 0.))
        written = path.stat().st_mtime_ns
        runtime()  # unchanged pose
        self.assertEqual(path.stat().st_mtime_ns, written)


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

    def assert_held(self):
        """These losses end a goal without blocked_wait_s; with it the car waits and keeps the goal."""
        self.assertEqual((self.node.active, self.node.fault, self.node.reason), (True, False, 'waiting_for_inputs'))
        self.node.pub = Mock()
        self.node.tick()
        self.assertFalse(self.sent()['allow_motion'])
        self.node.client.send_goal_async.assert_not_called()

    def test_lost_odometry_still_cancels_goal(self):
        self.register()
        self.node.on_goal(self.goal)
        self.node.odom_at -= 1.1
        self.node.tick()
        self.assert_held()

    def test_registration_failure_survives_runtime_cancel(self):
        self.register()
        self.node.on_goal(self.goal)
        self.node.localization.update(Header(frame_id='map'))
        self.node.tick()
        self.assert_held()
        self.node.cancel_service(None, Mock())
        self.register()
        self.node.tick()
        self.assertFalse(self.node.active)

    def test_guard_state_gap_within_timeout_keeps_goal(self):
        self.register()
        self.node.on_goal(self.goal)
        self.node.guard_at -= 1.1
        self.node.tick()
        self.assert_held()

    def test_fresh_tf_and_scans_cannot_substitute_for_registration(self):
        self.register()
        self.node.on_goal(self.goal)
        self.node.localization.update(Header(frame_id='map'))
        self.feed_live_transforms()
        self.node.tick()
        self.assert_held()

    def test_republished_old_registration_still_expires(self):
        self.register()
        self.node.on_goal(self.goal)
        self.node.localization.observed_ns -= 2_000_000_000
        self.feed_live_transforms()
        self.node.tick()
        self.assert_held()

    def place(self, x, yaw=0.):
        tf = TransformStamped(header=Header(stamp=self.node.get_clock().now().to_msg(), frame_id='map'),
                              child_frame_id='base_footprint')
        tf.transform.translation.x = x
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw/2), math.cos(yaw/2)
        self.node.buffer.lookup_transform = Mock(return_value=tf)

    def sent(self):
        return json.loads(self.node.pub.publish.call_args.args[0].data)

    def test_late_inputs_hold_the_goal_and_continue(self):
        self.start()
        self.node.pub = Mock()
        self.fresh_tick()
        self.assertTrue(self.sent()['allow_motion'])
        handle = self.node.goal_handle
        for lose in (lambda: setattr(self.node, 'odom_at', self.node.odom_at-1.1),
                     lambda: self.node.localization.update(Header(frame_id='map')),
                     lambda: setattr(self.node, 'guard_at', self.node.guard_at-1.5)):
            lose()
            self.node.tick()
            self.assertEqual((self.node.active, self.node.fault, self.node.reason), (True, False, 'waiting_for_inputs'))
            self.assertFalse(self.sent()['allow_motion'])
            self.guard_epoch(42)
            self.fresh_tick()
            self.assertTrue(self.sent()['allow_motion'])
            self.assertEqual(self.node.reason, 'navigating')
        handle.cancel_goal_async.assert_not_called()
        self.assertEqual(self.node.client.send_goal_async.call_count, 1)

    def test_goal_ends_when_inputs_stay_away(self):
        self.start()
        self.node.localization.update(Header(frame_id='map'))
        self.node.tick()
        self.node.blocked_since -= 121.
        self.node.tick()
        self.assertEqual((self.node.active, self.node.fault), (False, False))
        self.fresh_tick()
        self.assertFalse(self.node.active)

    def test_stop_during_a_hold_ends_the_goal(self):
        self.start()
        self.node.localization.update(Header(frame_id='map'))
        self.node.tick()
        self.assertTrue(self.node.active)
        self.node.on_guard(String(data=json.dumps(dict(
            authority_state='DISARMED', command_mode='IDLE', authority_epoch=43))))
        self.assertFalse(self.node.active)
        self.guard_epoch(44)
        self.fresh_tick()
        self.assertFalse(self.node.active)

    def test_localization_that_returns_elsewhere_never_drives(self):
        for x, yaw, ok in ((.2, .1, True), (1., 0., False), (0., 3.1, False)):
            self.start()
            self.node.fault = False
            self.place(0.)
            self.register()
            self.node.tick()
            self.node.localization.update(Header(frame_id='map'))
            self.node.tick()
            self.place(x, yaw)
            self.register()
            self.node.odom_at -= 1.1  # the last cause is not the localization
            self.node.tick()
            self.node.odom_at += 1.1
            self.node.tick()
            self.assertEqual((self.node.active, self.node.fault), (ok, not ok), (x, yaw))
            if not ok:
                self.assertEqual(self.node.reason, 'localization_jumped')
                self.node.cancel_service(None, Mock())
            self.node.active = self.node.fault = False

    def test_lost_authority_is_never_retried(self):
        self.start()
        self.guard_epoch(43)
        self.abort()
        self.assertFalse(self.node.active)
        self.assertTrue(self.node.fault)
        self.assertIsNone(self.node.requested)


class BackOff(BlockedGoal):
    """A footprint touching an obstacle: back off first, then plan again under the same goal."""

    def setUp(self):
        super().setUp()
        self.node.destroy_node()
        self.node = GoalNavigator(parameter_overrides=[Parameter(k, value=v) for k, v in dict(
            localization_health_timeout_s=1.25, blocked_wait_s=120., escape_half_x_m=.2357,
            escape_half_y_m=.1757, min_turn_radius_m=.5).items()])
        self.addCleanup(self.node.destroy_node)
        self.node.count_publishers = Mock(return_value=1)
        self.node.client.server_is_ready = Mock(return_value=True)
        self.node.client.send_goal_async = Mock()
        self.feed_live_transforms()
        self.guard_epoch(42)

    def costmap(self, blocked):
        grid = OccupancyGrid()
        grid.info.width = grid.info.height = 80
        grid.info.resolution = .05
        grid.info.origin.position.x = grid.info.origin.position.y = -2.
        grid.data = [100 if blocked(-2+(c+.5)*.05) else 0 for _ in range(80) for c in range(80)]
        self.node.on_grid(grid)

    def stuck_twice(self):
        self.start()
        self.abort()
        self.node.retry_at = 0.
        self.fresh_tick()
        self.node.pending, self.node.goal_handle = None, Mock()
        self.abort()
        self.node.retry_at = 0.
        self.node.pub = Mock()
        self.sends = self.node.client.send_goal_async.call_count

    def tick_at(self, x):
        self.register()
        self.place(x)
        self.node.tick()
        return self.sent()

    def test_backs_off_then_plans_again(self):
        self.stuck_twice()
        self.costmap(lambda x: x > .2)
        state = self.tick_at(0.)
        self.assertEqual((state['reason'], state['allow_motion']), ('backing_off', False))
        self.assertEqual(state['escape'], [-.08, -0.])
        self.assertEqual(self.tick_at(-.03)['escape'][0], -.08)
        state = self.tick_at(-.16)
        self.assertEqual((state['escape'], state['reason']), (None, 'waiting_for_clear_path'))
        self.assertEqual(self.node.client.send_goal_async.call_count, self.sends)
        self.node.retry_at = 0.
        self.tick_at(-.16)
        self.assertEqual(self.node.client.send_goal_async.call_count, self.sends+1)

    def test_one_failure_or_open_floor_only_retries(self):
        self.start()
        self.abort()
        self.costmap(lambda x: x > .2)
        self.node.retry_at = 0.
        self.node.pub = Mock()
        self.assertIsNone(self.tick_at(0.)['escape'])
        self.node.pending, self.node.goal_handle = None, Mock()
        self.abort()
        self.node.retry_at = 0.
        self.costmap(lambda x: x > 1.)
        self.assertIsNone(self.tick_at(0.)['escape'])
        self.assertIsNotNone(self.node.pending)

    def test_no_way_out_stays_put_and_says_so(self):
        self.stuck_twice()
        self.costmap(lambda x: abs(x) > .2)
        state = self.tick_at(0.)
        self.assertEqual((state['escape'], state['reason'], state['active']), (None, 'no_room_to_back_off', True))

    def test_guard_hold_or_closing_gap_ends_it(self):
        self.stuck_twice()
        self.costmap(lambda x: x > .2)
        self.tick_at(0.)
        self.node.backing['moved_at'] -= 4.1
        self.assertEqual(self.tick_at(0.)['reason'], 'no_room_to_back_off')
        self.node.stuck, self.node.retry_at = 2, 0.
        self.assertIsNotNone(self.tick_at(0.)['escape'])
        self.costmap(lambda x: abs(x) > .2)
        self.assertIsNone(self.tick_at(0.)['escape'])

    def test_stop_loss_and_stale_costmap_never_move(self):
        self.stuck_twice()
        self.costmap(lambda x: x > .2)
        self.node.grid_at -= 5.
        self.assertIsNone(self.tick_at(0.)['escape'])
        self.stuck_twice()
        self.costmap(lambda x: x > .2)
        self.assertIsNotNone(self.tick_at(0.)['escape'])
        self.node.odom_at -= 2.
        self.node.tick()
        self.assertEqual((self.sent()['escape'], self.sent()['reason']), (None, 'waiting_for_inputs'))
        self.stuck_twice()
        self.costmap(lambda x: x > .2)
        self.assertIsNotNone(self.tick_at(0.)['escape'])
        self.guard_epoch(43)  # B, ESTOP or a mode change
        self.node.tick()
        self.assertEqual((self.sent()['escape'], self.sent()['active']), (None, False))
