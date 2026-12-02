"""joy_node + gamepad_teleop. Needs the running demo runtime (/robot/*); never starts the chassis."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = str(Path(get_package_share_directory('gamepad_teleop')) / 'config/gamepad.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=config),
        DeclareLaunchArgument('with_joy_driver', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('device_id', default_value='0'),
        # joy_node republishes the current state at this rate, so a silent pad still looks fresh
        # while connected; unplugging stops /joy and the teleop node stops TELEOP.
        Node(package='joy', executable='joy_node', name='joy_node', output='screen',
             condition=IfCondition(LaunchConfiguration('with_joy_driver')),
             parameters=[{'device_id': LaunchConfiguration('device_id'), 'deadzone': 0.05,
                          'autorepeat_rate': 20.0}]),
        Node(package='gamepad_teleop', executable='gamepad_teleop', name='gamepad_teleop',
             output='screen', parameters=[LaunchConfiguration('config')]),
    ])
