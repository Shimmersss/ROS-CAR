"""joy_node + gamepad_teleop. Needs a running /robot/* runtime (demo or navigation); never starts the chassis."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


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


def joy_input(context):
    """Reader of the device, started again 2 s after it ends.

    joy_node crashes inside SDL when the receiver is unplugged (car, 2026-12-23) and the gamepad was dead until
    the whole robot restarted. respawn=True restarts only the empty container in Humble, not its components.
    A returned gamepad moves nothing: gamepad_teleop wants LB and a neutral throttle again."""
    def again(event, context):
        if context.is_shutdown:
            return None
        return [LogInfo(msg='Gamepad input ended; starting it again in 2 s'),
                TimerAction(period=2., actions=[OpaqueFunction(function=joy_input)])]

    # Keep the kHz raw path in-process. Only real device events can refresh
    # Joy. The limiter preserves timestamps, button edges and the 5% deadzone.
    return [ComposableNodeContainer(
        name='gamepad_input', namespace='', package='rclcpp_components',
        executable='component_container', output='screen', on_exit=again,
        composable_node_descriptions=[
            ComposableNode(
                package='joy_rate_limiter', plugin='JoyRateLimiter', name='joy_rate_limiter',
                parameters=[{'max_rate_hz': 50.0, 'axis_deadzone': 0.05}],
                extra_arguments=[{'use_intra_process_comms': True}]),
            ComposableNode(
                package='joy', plugin='joy::Joy', name='joy_node',
                remappings=[('joy', 'joy_raw')],
                parameters=[{'device_id': LaunchConfiguration('device_id'), 'deadzone': 0.0,
                             'coalesce_interval_ms': 8, 'autorepeat_rate': 0.0}],
                extra_arguments=[{'use_intra_process_comms': True}]),
        ])]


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
        OpaqueFunction(function=joy_input, condition=IfCondition(LaunchConfiguration('with_joy_driver'))),
        OpaqueFunction(function=teleop),
    ])
