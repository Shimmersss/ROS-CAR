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
        'mapping_zero_handoff': get('mapping_zero_handoff') == 'true',
        'auto_resume': get('auto_resume') == 'true',
        'manual_override': get('manual_override') == 'true',
        'path_clearance': get('path_clearance') == 'true',
        'ignore_near_returns': get('ignore_near_returns') == 'true',
        'ignore_scan_age': get('ignore_scan_age') == 'true',
        'ignore_scan_timeout': get('ignore_scan_timeout') == 'true',
    })
    # Match the manual guard ceiling. The gamepad selects the actual gear.
    # Leave saved-map navigation and the planner's safety profile untouched.
    if get('mapping_zero_handoff') == 'true' and get('mapping_high_gear') == 'true':
        params.append(dict(external_max_linear_mps=0.50, external_max_reverse_mps=0.30))
    return [Node(package='motion_guard', executable='guard', parameters=params, output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('safety_config'),
        DeclareLaunchArgument('mapping_zero_handoff', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('auto_resume', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('manual_override', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('path_clearance', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('mapping_high_gear', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('motion_enabled', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('emergency_kws_required', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('directional_clearance', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('resume_on_clear', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('ignore_near_returns', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('ignore_scan_age', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('ignore_scan_timeout', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=start),
    ])
