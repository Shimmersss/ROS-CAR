"""Evaluate navigation.launch.py's node list with the ESTIMATED profiles (no process starts).

Run in a Humble overlay that built navigation_bringup and motion_guard. Checks that the
estimate configs pass the launch-time validation and that runtime_gateway reroutes the
velocity adapter and gates the goal navigator."""
import importlib.util
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

share = Path(get_package_share_directory('navigation_bringup'))
spec = importlib.util.spec_from_file_location('nav_launch', share/'launch/navigation.launch.py')
nav = importlib.util.module_from_spec(spec)
spec.loader.exec_module(nav)


def evaluate(**overrides):
    context = LaunchContext()
    for entity in nav.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            context.launch_configurations[entity.name] = overrides.get(
                entity.name, ''.join(s.perform(context) for s in entity.default_value))
    return nav.start(context)


def params(nodes, executable):
    found = [n for n in nodes if getattr(n, 'node_executable', None) == executable]
    assert len(found) == 1, executable
    def text(value):  # normalized launch parameters: tuples of substitutions
        if isinstance(value, tuple) and all(hasattr(x, 'perform') for x in value):
            return yaml.safe_load(''.join(x.perform(LaunchContext()) for x in value))
        return value
    merged = {}
    for p in found[0]._Node__parameters:
        if isinstance(p, dict):
            merged.update({str(text(k)): text(v) for k, v in p.items()})
    return merged


def nav2_config(nodes):
    controller = next(node for node in nodes if getattr(node, 'node_executable', None) == 'controller_server')
    return yaml.safe_load(controller._Node__parameters[0].evaluate(LaunchContext()).read_text())


estimate = dict(task='goal', mode='mapping', mid360_config=str(share/'config/mid360_estimate.yaml'),
                safety_config=str(share/'config/safety_estimate.yaml'), rectangular_footprint='true')
nodes = evaluate(**estimate, runtime_gateway='true')
guard_overrides = params(nodes, 'guard')
assert guard_overrides['radar_required'] and guard_overrides['scan_frame'] == 'mid360_scan'
assert params(nodes, 'velocity_adapter')['output_topic'] == '/navigation/cmd_vel_request'
assert params(nodes, 'goal_navigator')['runtime_state_topic'] == '/robot/state'
nodes = evaluate(**estimate)
assert params(nodes, 'velocity_adapter')['output_topic'] == '/chassis/cmd_vel'
assert 'runtime_state_topic' not in params(nodes, 'goal_navigator')
config = nav2_config(nodes)
assert config['planner_server']['ros__parameters']['GridBased']['motion_model_for_search'] == 'DUBIN'
assert not config['controller_server']['ros__parameters']['FollowPath']['allow_reversing']
assert not params(nodes, 'guard')['directional_clearance']
assert params(nodes, 'lio_odom_bridge')['check_pose_jump'] is True
assert config['controller_server']['ros__parameters']['progress_checker']['required_movement_radius'] == .1

trial = evaluate(**estimate, check_progress='false', check_lio_pose_jump='false')
assert params(trial, 'lio_odom_bridge')['check_pose_jump'] is False
assert nav2_config(trial)['controller_server']['ros__parameters']['progress_checker']['required_movement_radius'] == -1.

maneuvers = evaluate(**estimate, ackermann_maneuvers='true', min_turn_radius_m='0.50')
config = nav2_config(maneuvers)
planner = config['planner_server']['ros__parameters']['GridBased']
controller = config['controller_server']['ros__parameters']
assert planner['motion_model_for_search'] == 'REEDS_SHEPP' and planner['minimum_turning_radius'] == .5
assert controller['FollowPath']['allow_reversing'] and not controller['FollowPath']['use_rotate_to_heading']
assert controller['goal_checker']['xy_goal_tolerance'] == .08
assert config['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'].endswith('follow_maneuvers.xml')
assert params(maneuvers, 'ackermann_smoother')['min_turn_radius_m'] == .5
assert params(maneuvers, 'velocity_adapter')['max_reverse_mps'] == .1
assert params(maneuvers, 'goal_navigator')['retry_aborted_goal'] is True
directional = evaluate(**estimate, ackermann_maneuvers='true', directional_clearance='true')
assert params(directional, 'guard')['directional_clearance'] is True
footprint = nav2_config(directional)['global_costmap']['global_costmap']['ros__parameters']
half_width = yaml.safe_load(footprint['footprint'])[0][1]
assert .30 < half_width < .35, half_width
for overrides in ({'lidar': 'n10p'}, {'guard_scan_required': 'false'}, {'with_guard': 'false'},
                  {'task': 'follow'}, {'goal_xy_tolerance_m': 'nan'}):
    try:
        evaluate(**{**estimate, 'ackermann_maneuvers': 'true', **overrides})
        raise AssertionError(f'unsafe or invalid maneuver configuration accepted: {overrides}')
    except ValueError:
        pass

split = evaluate(**estimate, runtime_gateway='true', with_guard='false')
assert all(getattr(node, 'node_executable', None) != 'guard' for node in split)
assert params(split, 'velocity_adapter')['output_topic'] == '/navigation/cmd_vel_request'
assert params(split, 'goal_navigator')['runtime_state_topic'] == '/robot/state'
split_spec = importlib.util.spec_from_file_location(
    'navigation_guard_launch', share/'launch/navigation_guard.launch.py')
guard_launch = importlib.util.module_from_spec(split_spec)
split_spec.loader.exec_module(guard_launch)
context = LaunchContext()
context.launch_configurations.update(safety_config=estimate['safety_config'],
                                     motion_enabled='false', emergency_kws_required='true',
                                     directional_clearance='false', ignore_near_returns='false',
                                     ignore_scan_age='false', ignore_scan_timeout='false')
standalone = params(guard_launch.start(context), 'guard')
for key in ('ignore_near_returns', 'ignore_scan_age', 'ignore_scan_timeout'):
    assert standalone.pop(key) is False
assert standalone == guard_overrides
context.launch_configurations['directional_clearance'] = 'true'
assert params(guard_launch.start(context), 'guard')['directional_clearance'] is True
context.launch_configurations.update(ignore_near_returns='true', ignore_scan_timeout='true')
assert params(guard_launch.start(context), 'guard')['ignore_scan_timeout'] is True
try:
    evaluate(**{**estimate, 'mid360_config': str(share/'config/mid360.yaml')}, with_guard='false')
    raise AssertionError('the measured-only default mount must stay unconfirmed')
except ValueError as exc:
    assert 'unconfirmed' in str(exc)
try:
    evaluate(**{**estimate, 'task': 'follow'}, runtime_gateway='true')
    raise AssertionError('runtime_gateway outside task:=goal must fail')
except ValueError as exc:
    assert 'task:=goal' in str(exc)
print('PASS: shared lidar guard parameters, guard-free module validation, gateway and goal wiring')
