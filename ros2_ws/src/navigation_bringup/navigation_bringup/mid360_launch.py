"""Launch helpers for the MID360 chain (driver, Point-LIO, bridge, scan, static mounts)."""
import atexit
import ipaddress
import json
import tempfile
from pathlib import Path
import yaml
from launch_ros.actions import Node


def load(path):
    cfg = yaml.safe_load(Path(path).read_text())
    for section in ('network', 'mount', 'scan', 'lio', 'cloud_map'):
        if not isinstance(cfg.get(section), dict):
            raise ValueError('mid360 config missing section: '+section)
    for key in ('host_ip', 'lidar_ip'):
        ipaddress.IPv4Address(str(cfg['network'][key]))
    return cfg


def _temp(prefix, suffix, text):
    out = tempfile.NamedTemporaryFile(mode='w', prefix=prefix, suffix=suffix, delete=False)
    out.write(text)
    out.close()
    atexit.register(lambda: Path(out.name).unlink(missing_ok=True))
    return out.name


def driver_config_json(cfg):
    host, lidar = str(cfg['network']['host_ip']), str(cfg['network']['lidar_ip'])
    ports = dict(cmd_data_port=56100, push_msg_port=56200, point_data_port=56300,
                 imu_data_port=56400, log_data_port=56500)
    host_info = {}
    for key, port in ports.items():
        name = key.replace('_port', '')
        host_info[name+'_ip'] = '' if name == 'log_data' else host
        host_info[key] = port+1
    return json.dumps({
        'lidar_summary_info': {'lidar_type': 8},
        'MID360': {'lidar_net_info': ports, 'host_net_info': host_info},
        # Points stay in the sensor frame; the mount lives in TF, not in the driver.
        'lidar_configs': [{'ip': lidar, 'pcl_data_type': 1, 'pattern_mode': 0,
                           'extrinsic_parameter': dict(roll=0., pitch=0., yaw=0., x=0, y=0, z=0)}],
    }, indent=1)


def driver_node(cfg, lidar_frame='mid360'):
    path = _temp('roscar-mid360-', '.json', driver_config_json(cfg))
    return Node(package='livox_ros_driver2', executable='livox_ros_driver2_node', name='mid360_driver',
                parameters=[dict(xfer_format=4, multi_topic=0, data_src=0, publish_freq=10.0,
                                 output_data_type=0, frame_id=lidar_frame, user_config_path=path,
                                 cmdline_input_bd_code='livox0000000001', lvx_file_path='')],
                output='screen')


def point_lio_node(params_file):
    return Node(package='point_lio', executable='pointlio_mapping', name='point_lio',
                parameters=[str(params_file)], output='screen')


def mount_params(cfg):
    m = cfg['mount']
    return dict(mount_confirmed=m.get('confirmed') is True, mount_xyz=[float(v) for v in m['xyz']],
                mount_rpy=[float(v) for v in m['rpy']])


def processing_nodes(cfg, base_frame='base_footprint', *, check_pose_jump=True):
    """Bridge, scan and static mount TFs. Requires a confirmed mount (checked here)."""
    from .mid360_core import MountConfig, matrix_to_quat
    mount = MountConfig(dict(confirmed=cfg['mount'].get('confirmed'), xyz=cfg['mount']['xyz'],
                             rpy=cfg['mount']['rpy'],
                             imu_in_lidar=cfg['mount'].get('imu_in_lidar', [.011, .02329, -.04412])))
    q = matrix_to_quat(mount.base_lidar[:3, :3])
    params = mount_params(cfg)
    s, lio = cfg['scan'], cfg['lio']
    scan = dict(params, angle_increment_deg=float(s['angle_increment_deg']), range_min=float(s['range_min']),
                range_max=float(s['range_max']), min_height_m=float(s['min_height_m']),
                max_height_m=float(s['max_height_m']), body_length_m=float(s['body_length_m']),
                body_width_m=float(s['body_width_m']), body_padding_m=float(s['body_padding_m']))
    bridge = dict(params, imu_in_lidar=[float(v) for v in cfg['mount'].get(
        'imu_in_lidar', [.011, .02329, -.04412])], base_frame=base_frame, check_pose_jump=check_pose_jump,
        **{k: float(lio[k]) for k in ('max_height_m', 'max_tilt_deg', 'max_speed_mps',
                                       'max_yaw_rate_rps', 'max_tf_rate_hz')})
    xyz = [repr(v) for v in mount.xyz]
    return [
        Node(package='tf2_ros', executable='static_transform_publisher', name='mount_mid360',
             arguments=['--x', xyz[0], '--y', xyz[1], '--z', xyz[2], '--qx', str(q[0]), '--qy', str(q[1]),
                        '--qz', str(q[2]), '--qw', str(q[3]), '--frame-id', base_frame,
                        '--child-frame-id', 'mid360'], output='screen'),
        Node(package='tf2_ros', executable='static_transform_publisher', name='mount_mid360_scan',
             arguments=['--x', xyz[0], '--y', xyz[1], '--z', '0', '--frame-id', base_frame,
                        '--child-frame-id', 'mid360_scan'], output='screen'),
        Node(package='navigation_bringup', executable='lio_odom_bridge', name='mid360_lio_bridge',
             parameters=[bridge], output='screen'),
        Node(package='navigation_bringup', executable='mid360_scan', name='mid360_scan',
             parameters=[scan], output='screen'),
    ]
