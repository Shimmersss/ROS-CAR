"""Real Humble MPPI through a tight right turn on a car that turns tighter than commanded.

On 2026-12-22 the guard latched a fault because the wheels reached 0.521 rad/s against a 0.5 limit.
In the 2026-12-17 drives the wheels exceeded the command by up to 1.68 times. Synthetic, no hardware.
YAW_RATIO=1 reproduces the old command limit.
"""
import json
import math
import os
import signal
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import FollowPath
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from std_msgs.msg import String

from navigation_bringup import mppi
from navigation_bringup.velocity_adapter import VelocityAdapter
from test_obstacle_wait_navigation_runtime import Car

LIMIT, SPEED, RADIUS = .5, .18, .55
OVERSHOOT = float(os.getenv('OVERSHOOT', '1.68'))
if 'YAW_RATIO' in os.environ:
    mppi.YAW_FEEDBACK_RATIO = float(os.environ['YAW_RATIO'])


def route():
    """1 m ahead, 90 degrees to the right, 1 m on."""
    out = [(.05*i, 0., 0.) for i in range(20)]
    n = 18
    out += [(1.+RADIUS*math.sin(a), -RADIUS*(1-math.cos(a)), -a) for a in (math.pi/2*i/n for i in range(n+1))]
    return out + [(1.+RADIUS, -RADIUS-.05*i, -math.pi/2) for i in range(1, 21)]


def main(tmp):
    safety = dict(max_linear_mps=.20, max_reverse_mps=.20, max_angular_rps=LIMIT,
                  mount_calibrated=True, geometry_confirmed=True, stopping_model_confirmed=True)
    share = Path(get_package_share_directory('navigation_bringup'))
    data = yaml.safe_load((share/'config/nav2.yaml').read_text())
    data['controller_server']['ros__parameters'].update(odom_topic='/navigation/lio_odom')
    data['controller_server']['ros__parameters']['goal_checker']['xy_goal_tolerance'] = .08  # as on the car
    data['local_costmap']['local_costmap']['ros__parameters']['footprint'] = '[[.236,.176],[.236,-.176],[-.236,-.176],[-.236,.176]]'
    mppi.configure(share, data, safety, SPEED, SPEED, .5)
    config = Path(tmp)/'controller.yaml'
    config.write_text(yaml.safe_dump(data))
    car = Car()
    car.segments = []
    adapter = VelocityAdapter(parameter_overrides=[
        Parameter('mppi_forward', value=SPEED), Parameter('max_reverse_mps', value=SPEED),
        Parameter('half_x', value=.236), Parameter('half_y', value=.176), Parameter('min_turn_radius_m', value=.5),
        Parameter('max_angular_rps', value=mppi.yaw_limit(safety)), Parameter('output_topic', value='/navigation/cmd_vel_request')])
    executor = SingleThreadedExecutor()
    executor.add_node(car)
    executor.add_node(adapter)
    state = car.create_publisher(String, '/navigation/state', 1)
    car.create_timer(.05, lambda: state.publish(String(data=json.dumps(dict(
        stamp_ns=car.get_clock().now().nanoseconds, task='goal', armed_epoch=23, ready=True, active=True,
        fault=False, allow_motion=True, reason='test')))))
    track = []

    def drive():
        if adapter.command is None:
            return
        t = adapter.command.twist
        w = t.angular.z*(OVERSHOOT if t.angular.z*t.linear.x < 0 else 1.)
        car.command, car.command_at = (t.linear.x, w), adapter.command_at
        track.append((car.x, car.y, car.v, car.w, t.angular.z))
    car.create_timer(.02, drive)
    service = car.create_client(ChangeState, '/controller_server/change_state')
    action = ActionClient(car, FollowPath, '/follow_path')
    exe = Path(get_package_share_directory('nav2_controller')).parents[1]/'lib/nav2_controller/controller_server'
    proc = subprocess.Popen([str(exe), '--ros-args', '--params-file', str(config), '-r', 'cmd_vel:=/navigation/cmd_vel_raw'],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def wait(predicate, timeout):
        end = time.monotonic()+timeout
        while not predicate():
            assert proc.poll() is None and time.monotonic() < end, (car.x, car.y, car.yaw)
            executor.spin_once(timeout_sec=.02)

    try:
        wait(service.service_is_ready, 10)
        for transition in (1, 3):
            request = ChangeState.Request()
            request.transition.id = transition
            future = service.call_async(request)
            wait(future.done, 15)
            assert future.result().success
        wait(action.server_is_ready, 10)
        goal = FollowPath.Goal(controller_id='FollowPath', goal_checker_id='goal_checker')
        goal.path.header.frame_id = 'odom'
        points = route()
        for x, y, yaw in points:
            p = PoseStamped()
            p.header.frame_id = 'odom'
            p.pose.position.x, p.pose.position.y = x, y
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            goal.path.poses.append(p)
        started = time.monotonic()
        future = action.send_goal_async(goal)
        wait(future.done, 5)
        result = future.result().get_result_async()
        wait(result.done, 60)
        took = time.monotonic()-started
        end = math.hypot(car.x-points[-1][0], car.y-points[-1][1])
        off = max(min(math.hypot(x-a, y-b) for a, b, _ in points) for x, y, *_ in track)
        measured, commanded = max(abs(r[3]) for r in track), max(abs(r[4]) for r in track)
        print(f'status {result.result().status}, {took:.0f} s, end error {end:.2f} m, off path {off:.2f} m, '
              f'yaw command {commanded:.3f}, wheels {measured:.3f} of {LIMIT} rad/s', flush=True)
        # MPPI cuts this corner by about 0.3 m on an empty costmap, with either limit.
        assert result.result().status == 4 and end < .15 and off < .4
        assert measured <= LIMIT, 'the guard would latch a fault here'
    finally:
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
    rclpy.init()
    try:
        with TemporaryDirectory() as directory:
            main(directory)
    finally:
        rclpy.shutdown()
    print('PASS tight right turn stays inside the guard yaw limit')
