"""MID360 bring-up without navigation or motion: driver, optional Point-LIO and, only with a
confirmed mount, the odometry bridge, scan and static mount TFs."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from navigation_bringup import mid360_launch


def start(context):
    get = lambda k: LaunchConfiguration(k).perform(context)
    cfg = mid360_launch.load(get('mid360_config'))
    nodes = []
    if get('start_driver') == 'true':
        nodes.append(mid360_launch.driver_node(cfg))
    if get('with_lio') == 'true':
        nodes.append(mid360_launch.point_lio_node(get('point_lio_config')))
    if cfg['mount'].get('confirmed') is True:
        nodes.extend(mid360_launch.processing_nodes(cfg))
    return nodes


def generate_launch_description():
    root = Path(get_package_share_directory('navigation_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('mid360_config', default_value=str(root/'config/mid360.yaml')),
        DeclareLaunchArgument('point_lio_config', default_value=str(root/'config/point_lio_mid360.yaml')),
        DeclareLaunchArgument('start_driver', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('with_lio', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=start)])
