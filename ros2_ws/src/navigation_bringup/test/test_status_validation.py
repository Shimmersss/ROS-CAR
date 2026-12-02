"""Malformed navigation state must stop requests without killing the adapter."""
import json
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
