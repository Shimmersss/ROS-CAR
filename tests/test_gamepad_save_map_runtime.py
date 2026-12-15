"""Isolated ROS test: synthetic /joy -> real gamepad node -> real recorder -> map files -> announcer."""
import json
import os
import tempfile
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from roscar_interfaces.srv import SayText
from sensor_msgs.msg import Joy, PointCloud2

from gamepad_teleop.node import GamepadTeleop
from navigation_bringup.cloud_map_recorder import CloudMapRecorder
from navigation_bringup.mid360_core import pack_pcd_header_check, pointcloud2_xyz_cdr
from roscar_api.announcements import PhaseAnnouncements


def run(directory):
    pad = GamepadTeleop(parameter_overrides=[Parameter('save_map_axis', value=7)])
    speaker, robot = PhaseAnnouncements(), Node('save_map_test')
    executor = MultiThreadedExecutor(4)
    for node in (pad, speaker, robot):
        executor.add_node(node)
    spoken, commands = [], []

    def say(request, response):
        spoken.append(request.text)
        response.success, response.status = True, 'ok'
        return response

    robot.create_service(SayText, '/voice/say', say)
    robot.create_subscription(TwistStamped, '/robot/cmd_vel', commands.append, 10)
    joy_pub = robot.create_publisher(Joy, '/joy', 1)
    cloud_pub = robot.create_publisher(PointCloud2, '/navigation/lio_cloud', 2)
    map_pub = robot.create_publisher(OccupancyGrid, '/map', QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
    state = dict(axes=[0.]*8, buttons=[0]*11, grid=False)

    def joy():
        message = Joy(axes=state['axes'], buttons=state['buttons'])
        message.header.stamp = robot.get_clock().now().to_msg()
        joy_pub.publish(message)

    def grid():
        if not state['grid']:
            return
        message = OccupancyGrid()
        message.header.frame_id = 'map'
        message.info.width, message.info.height, message.info.resolution = 3, 2, .05
        message.info.origin.position.x, message.info.origin.orientation.w = -1.5, 1.
        message.data = [0, 100, -1, 0, 0, 100]
        map_pub.publish(message)
        now = robot.get_clock().now().nanoseconds*1e-9
        cloud_pub.publish(pointcloud2_xyz_cdr(now, 'odom', [[0., 0., 0.], [1., 1., 1.]]))

    robot.create_timer(.05, joy)
    robot.create_timer(.2, grid)

    def spin(seconds, until=lambda: False):
        end = time.monotonic()+seconds
        while time.monotonic() < end and not until():
            executor.spin_once(timeout_sec=.02)

    def hold():
        state['axes'] = [0.]*7+[1.]
        state['buttons'] = [0]*4+[1]+[0]*6
        spin(1.5)
        state['axes'], state['buttons'] = [0.]*8, [0]*11

    def expect(text):
        count = len(spoken)
        hold()
        spin(5., lambda: len(spoken) > count)
        assert spoken[count:] == [text], (text, spoken)
        spin(1.)
        assert len(spoken) == count+1, spoken

    spin(2.)
    expect('没有在建图，无法保存')             # no recorder: mapping is not running
    recorder = CloudMapRecorder(parameter_overrides=[Parameter('map_dir', value=directory)])
    executor.add_node(recorder)
    spin(2.)
    expect('地图保存失败')                     # recorder runs but has no /map yet
    assert not os.listdir(directory)
    state['grid'] = True
    spin(2.)
    expect('地图已保存')
    files = sorted(Path(directory).iterdir())
    assert [f.suffix for f in files] == ['.pcd', '.pgm', '.yaml'], files
    assert len({f.stem for f in files}) == 1
    assert pack_pcd_header_check(files[0].read_bytes()) == 2
    assert files[1].read_bytes() == b'P5\n3 2\n255\n'+bytes([254, 254, 0, 254, 0, 205])
    assert 'image: '+files[1].name in files[2].read_text()
    before = {f: f.read_bytes() for f in files}
    expect('地图已保存')                       # a second save gets its own name
    assert len(os.listdir(directory)) == 6
    assert all(f.read_bytes() == blob for f, blob in before.items())
    assert not commands and pad.count_publishers('/robot/cmd_vel') == 0  # never takes control
    print('spoken', json.dumps(spoken, ensure_ascii=False))
    for node in (recorder, pad, speaker, robot):
        node.destroy_node()


if __name__ == '__main__':
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as directory:
            run(directory)
    finally:
        rclpy.try_shutdown()
    print('PASS gamepad map save')
