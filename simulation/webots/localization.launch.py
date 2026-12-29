"""Start the project MID360 chain against the benchmark without a hardware driver."""
from pathlib import Path
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetParameter


def generate_launch_description():
    navigation = Path(get_package_share_directory('navigation_bringup'))
    safety = Path(get_package_share_directory('navigation_bringup')) / 'config' / 'safety_estimate.yaml'
    config = Path(os.environ.get('WEBOTS_CONFIG_DIR', '/tmp'))
    parameters = dict(mode='localization', lidar='mid360', start_lidar_driver='false',
                      with_guard='false', motion_enabled='false', publish_odom_tf='false',
                      map=os.environ['WEBOTS_MAP_FILE'],
                      cloud_map=os.environ['WEBOTS_REFERENCE_PCD'], nav_speed_mps='0.10',
                      rectangular_footprint='true', min_turn_radius_m='0.50',
                      safety_config=str(safety), mid360_config=str(config / 'webots_mid360.yaml'),
                      point_lio_config=str(config / 'webots_point_lio.yaml'))
    return LaunchDescription([
        SetParameter(name='use_sim_time', value=True),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(navigation / 'launch/navigation.launch.py')),
                                 launch_arguments=parameters.items())
    ])
