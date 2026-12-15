"""joy_node + gamepad_teleop. Needs a running /robot/* runtime (demo or navigation); never starts the chassis."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def teleop(context):
    overrides = {'follow_mode': LaunchConfiguration('follow_mode').perform(context),
                 'high_gear_enabled': LaunchConfiguration('high_gear_enabled').perform(context) == 'true'}
    overrides['nav_gears'] = LaunchConfiguration('nav_gears').perform(context) == 'true'
    overrides['estop_service'] = LaunchConfiguration('estop_service').perform(context)
    for name in ('follow_button', 'navigation_button', 'reset_button', 'save_map_axis', 'map_action_axis'):
        button = LaunchConfiguration(name).perform(context)
        if button:  # empty keeps the config file's button mapping
            overrides[name] = int(button)
    return [Node(package='gamepad_teleop', executable='gamepad_teleop', name='gamepad_teleop',
                 output='screen', parameters=[LaunchConfiguration('config'), overrides])]


def generate_launch_description():
    config = str(Path(get_package_share_directory('gamepad_teleop')) / 'config/gamepad.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=config),
        DeclareLaunchArgument('with_joy_driver', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('device_id', default_value='0'),
        # Navigation entry: follow_button:=3 follow_mode:=NAVIGATION makes deadman+Y ask the
        # navigation runtime for NAVIGATION instead of the demo's FOLLOW.
        DeclareLaunchArgument('follow_button', default_value=''),
        DeclareLaunchArgument('navigation_button', default_value=''),
        DeclareLaunchArgument('reset_button', default_value=''),
        DeclareLaunchArgument('map_action_axis', default_value=''),
        DeclareLaunchArgument('save_map_axis', default_value=''),
        DeclareLaunchArgument('estop_service', default_value='/control/estop'),
        DeclareLaunchArgument('follow_mode', default_value='FOLLOW', choices=['FOLLOW', 'NAVIGATION']),
        DeclareLaunchArgument('nav_gears', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('high_gear_enabled', default_value='false', choices=['true', 'false']),
        # joy_node republishes the current state at this rate, so a silent pad still looks fresh
        # while connected; unplugging stops /joy and the teleop node stops TELEOP.
        Node(package='joy', executable='joy_node', name='joy_node', output='screen',
             condition=IfCondition(LaunchConfiguration('with_joy_driver')),
             remappings=[('joy', 'joy_raw')],
             parameters=[{'device_id': LaunchConfiguration('device_id'), 'deadzone': 0.05,
                          # Coalesce noisy axis events before DDS and the downstream limiter.
                          'coalesce_interval_ms': 8, 'autorepeat_rate': 20.0}]),
        # A noisy stick floods joy_raw (>1000 Hz); cap it before the Python teleop. Buttons pass at once.
        Node(package='joy_rate_limiter', executable='joy_rate_limiter', name='joy_rate_limiter',
             output='screen', condition=IfCondition(LaunchConfiguration('with_joy_driver')),
             parameters=[{'max_rate_hz': 50.0}]),
        OpaqueFunction(function=teleop),
    ])
