"""Standalone MID360 goal-navigation guard for the demo runtime."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from navigation_bringup.guard_profile import guard_parameters, read_safety


def start(context):
    def get(name):
        return LaunchConfiguration(name).perform(context)

    safety = get('safety_config')
    read_safety(safety)
    follow_path = Path(get_package_share_directory('navigation_bringup'))/'config/follow.yaml'
    follow = yaml.safe_load(follow_path.read_text())['navigation_follow_goal']['ros__parameters']
    params = guard_parameters(safety, follow, lidar='mid360', task='goal', scan='auto',
                              motion_enabled=get('motion_enabled') == 'true',
                              emergency_kws_required=get('emergency_kws_required') == 'true',
                              directional_clearance=get('directional_clearance') == 'true',
                              resume_on_clear=get('resume_on_clear') == 'true')
    params.append({
        'ignore_near_returns': get('ignore_near_returns') == 'true',
        'ignore_scan_age': get('ignore_scan_age') == 'true',
        'ignore_scan_timeout': get('ignore_scan_timeout') == 'true',
    })
    return [Node(package='motion_guard', executable='guard', parameters=params, output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('safety_config'),
        DeclareLaunchArgument('motion_enabled', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('emergency_kws_required', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('directional_clearance', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('resume_on_clear', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('ignore_near_returns', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('ignore_scan_age', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('ignore_scan_timeout', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=start),
    ])
