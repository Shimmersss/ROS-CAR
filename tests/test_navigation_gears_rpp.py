"""Real Humble RPP following one path in a synthetic corridor. No hardware or guard."""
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


def run(tmp):
    share = Path(get_package_share_directory('navigation_bringup'))
    data = yaml.safe_load((share/'config/nav2.yaml').read_text())
    control = data['controller_server']['ros__parameters']
    control.update(speed_limit_topic='/navigation/speed_limit', odom_topic='/navigation/lio_odom')
    control['FollowPath'].update(desired_linear_vel=.5, min_approach_linear_velocity=.08,
                                 regulated_linear_scaling_min_speed=.08)
    config = Path(tmp)/'controller.yaml'
    config.write_text(yaml.safe_dump(data))
    car = Car()
    car.segments = WALLS
    adapter = VelocityAdapter(parameter_overrides=[
        Parameter('nav_gears', value=True), Parameter('command_loss_s', value=.5),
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
        for index, speed in enumerate((.3, .5, .1, .3)):
            if index:
                gear.publish(String(data=json.dumps(dict(stamp_ns=now(), epoch=23))))
            raw.clear()
            wait(lambda: len(raw) >= 4 and all(abs(v-speed) < 1e-5 for v in raw[-4:]), 3.)
            print('PASS on same FollowPath goal: RPP speed', raw[-1], flush=True)
        result = handle.get_result_async()
        wait(handle.cancel_goal_async().done)
        wait(result.done)
        assert result.result().status == 5  # GoalStatus.STATUS_CANCELED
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
            run(directory)
    finally:
        rclpy.shutdown()
