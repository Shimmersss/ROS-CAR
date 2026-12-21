"""Real Humble RPP or MPPI following one path in a synthetic corridor. No hardware or guard."""
import json
import os
from pathlib import Path
import signal
import subprocess
from tempfile import TemporaryDirectory
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import FollowPath
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from std_msgs.msg import String
from navigation_bringup.velocity_adapter import VelocityAdapter
from test_obstacle_wait_navigation_runtime import Car, WALLS


def run(tmp, mppi=False):
    slow = mppi and os.getenv('TEST_MPPI') == 'low'
    fwd, rev = (.10, .08) if slow else (.5, .3)
    share = Path(get_package_share_directory('navigation_bringup'))
    data = yaml.safe_load((share/'config/nav2.yaml').read_text())
    control = data['controller_server']['ros__parameters']
    control.update(speed_limit_topic='/navigation/speed_limit', odom_topic='/navigation/lio_odom')
    control['FollowPath'].update(desired_linear_vel=.5, min_approach_linear_velocity=.08,
                                 regulated_linear_scaling_min_speed=.08)
    if mppi:
        from navigation_bringup.mppi import configure
        local = data['local_costmap']['local_costmap']['ros__parameters']
        local['footprint'] = '[[0.25,0.16],[0.25,-0.16],[-0.25,-0.16],[-0.25,0.16]]'
        configure(share, data, dict(max_linear_mps=.12 if slow else .52, max_reverse_mps=.12 if slow else .32,
                                    mount_calibrated=True, geometry_confirmed=True, stopping_model_confirmed=True,
                                    max_angular_rps=.35 if slow else 1.), fwd, rev, .5)
    config = Path(tmp)/'controller.yaml'
    config.write_text(yaml.safe_dump(data))
    car = Car()
    car.segments = WALLS
    adapter = VelocityAdapter(parameter_overrides=[
        Parameter('mppi_forward', value=fwd if mppi else 0.),
        Parameter('max_reverse_mps', value=rev if mppi else 0.),
        Parameter('half_x', value=.25), Parameter('half_y', value=.16),
        Parameter('nav_gears', value=not slow), Parameter('command_loss_s', value=.5),
        Parameter('output_topic', value='/navigation/cmd_vel_request')])
    executor = SingleThreadedExecutor()
    executor.add_node(car)
    executor.add_node(adapter)
    gear = car.create_publisher(String, '/navigation/gear_request', 1)
    state = car.create_publisher(String, '/navigation/state', 1)
    raw = []
    car.create_subscription(Twist, '/navigation/cmd_vel_raw', lambda m: raw.append(m.linear.x), 1)
    now = lambda: car.get_clock().now().nanoseconds
    car.create_timer(.05, lambda: state.publish(String(data=json.dumps(dict(
        stamp_ns=now(), task='goal', armed_epoch=23, ready=True, active=True,
        fault=False, allow_motion=True, reason='test')))))
    service = car.create_client(ChangeState, '/controller_server/change_state')
    action = ActionClient(car, FollowPath, '/follow_path')
    exe = Path(get_package_share_directory('nav2_controller')).parents[1]/'lib/nav2_controller/controller_server'
    proc = subprocess.Popen([str(exe), '--ros-args', '--params-file', str(config),
                             '-r', 'cmd_vel:=/navigation/cmd_vel_raw'])

    def wait(predicate, timeout=8.):
        end = time.monotonic()+timeout
        while not predicate():
            assert proc.poll() is None and time.monotonic() < end, raw[-8:]
            executor.spin_once(timeout_sec=.02)

    try:
        wait(service.service_is_ready)
        for transition in (1, 3):
            request = ChangeState.Request()
            request.transition.id = transition
            future = service.call_async(request)
            wait(future.done)
            assert future.result().success
        wait(lambda: action.server_is_ready() and adapter.limit_pub.get_subscription_count() == 1)
        assert car.count_publishers('/cmd_vel') == 0
        if not slow:
            adapter.limit_controller()
        goal = FollowPath.Goal()
        goal.path.header.frame_id = 'odom'
        for i in range(81):
            p = PoseStamped()
            p.header.frame_id = 'odom'
            p.pose.position.x, p.pose.orientation.w = .05*i, 1.
            goal.path.poses.append(p)
        goal.controller_id, goal.goal_checker_id = 'FollowPath', 'goal_checker'
        future = action.send_goal_async(goal)
        wait(future.done)
        handle = future.result()
        assert handle.accepted
        if mppi:
            wait(lambda: adapter.preview.path is not None and adapter.preview.grid is not None)
            wait(lambda: adapter.command and adapter.command.twist.linear.x > (.05 if slow else .15))
            assert adapter.command.twist.linear.x <= fwd
            print('PASS MPPI', adapter.preview.path.header, adapter.command.twist.linear.x, flush=True)
            assert car.count_publishers('/cmd_vel') == 0
        for index, speed in enumerate(() if mppi else (.3, .5, .1, .3)):
            if index:
                gear.publish(String(data=json.dumps(dict(stamp_ns=now(), epoch=23))))
            raw.clear()
            wait(lambda: len(raw) >= 4 and all(abs(v-speed) < 1e-5 for v in raw[-4:]), 3.)
            print('PASS on same FollowPath goal: RPP speed', raw[-1], flush=True)
        result = handle.get_result_async()
        wait(handle.cancel_goal_async().done)
        wait(result.done)
        assert result.result().status == 5  # GoalStatus.STATUS_CANCELED
        if mppi:
            for i, p in enumerate(goal.path.poses):
                p.pose.position.x = -.025*i
            future = action.send_goal_async(goal)
            wait(future.done)
            handle = future.result()
            assert handle.accepted
            wait(lambda: adapter.command and adapter.command.twist.linear.x < (-.03 if slow else -.10))
            assert adapter.command.twist.linear.x >= -rev
            print('PASS MPPI reverse', adapter.command.twist.linear.x, flush=True)
            wait(handle.cancel_goal_async().done)
            wait(lambda: adapter.command and adapter.command.twist.linear.x == 0.)
            assert car.count_publishers('/cmd_vel') == 0
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        executor.shutdown()
        adapter.destroy_node()
        car.destroy_node()


if __name__ == '__main__':
    assert os.environ.get('ROS_DOMAIN_ID') == '184' and os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    rclpy.init()
    try:
        with TemporaryDirectory() as directory:
            run(directory, os.getenv('TEST_MPPI') in ('1', 'low'))
    finally:
        rclpy.shutdown()
