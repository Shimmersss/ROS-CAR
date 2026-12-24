"""Evaluate navigation.launch.py's node list with the ESTIMATED profiles (no process starts).

Run in a Humble overlay that built navigation_bringup and motion_guard. Checks that the
estimate configs pass the launch-time validation and that runtime_gateway reroutes the
velocity adapter and gates the goal navigator."""
import importlib.util
from tempfile import TemporaryDirectory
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
assert 'command_loss_s' not in params(nodes, 'velocity_adapter')
assert params(nodes, 'goal_navigator')['accept_clicked_point'] is False
with TemporaryDirectory() as tmp:
    cloud = Path(tmp)/'test.pcd'
    cloud.touch()
    profile = Path(tmp)/'profile.yaml'
    cfg = yaml.safe_load(Path(estimate['safety_config']).read_text())
    for timeout, expected in ((.2, .2), (.5, .5), (.7, .5)):
        cfg['/**']['ros__parameters'].update(request_timeout_s=timeout, reaction_s=1.5)
        profile.write_text(yaml.safe_dump(cfg))
        scoped = dict(estimate, mode='localization', map=str(profile), cloud_map=str(cloud),
                      safety_config=str(profile))
        trial = evaluate(**scoped, runtime_gateway='true', with_guard='false')
        assert params(trial, 'velocity_adapter')['command_loss_s'] == expected
        assert params(trial, 'goal_navigator')['accept_clicked_point'] is True
        assert params(trial, 'goal_navigator')['last_pose_file'].endswith('roscar/last_pose.json')
        assert params(trial, 'goal_navigator')['map_file'] == str(profile)
        assert params(trial, 'goal_navigator')['cloud_file'] == str(cloud)
        registration = params(trial, 'small_gicp_relocalization_node')
        assert registration['correction_odom_topic'] == params(trial, 'goal_navigator')['odom_topic']
        assert registration['tracking_dist_sq'] == 0.0225 and registration['max_dist_sq'] == 1.0
        assert registration['max_iterations'] == 20 and registration['max_result_age_s'] == 1.25
        assert params(evaluate(**scoped), 'goal_navigator')['accept_clicked_point'] is False
        assert 'last_pose_file' not in params(evaluate(**scoped), 'goal_navigator')
        assert 'command_loss_s' not in params(evaluate(**scoped), 'velocity_adapter')
    # Synthetic launch configuration only. The field profile stays unchanged.
    opts = dict(scoped, runtime_gateway='true', with_guard='false', nav_gears='true',
                directional_clearance='true', nav_speed_mps='0.10')
    for maximum, confirmed in ((.12, True), (.5, True), (.52, False)):
        cfg['/**']['ros__parameters'].update(max_linear_mps=maximum, stopping_model_confirmed=confirmed)
        profile.write_text(yaml.safe_dump(cfg))
        try:
            evaluate(**opts)
            raise AssertionError('insufficient or unconfirmed gear profile was accepted')
        except ValueError:
            pass
    cfg['/**']['ros__parameters']['stopping_model_confirmed'] = True
    profile.write_text(yaml.safe_dump(cfg))
    mppi = dict(opts, nav_controller='mppi', ackermann_maneuvers='true',
                nav_gears='false', safety_config=str(share/'config/safety_urdf.yaml'))
    slow = evaluate(**mppi)
    plugin = nav2_config(slow)['controller_server']['ros__parameters']['FollowPath']
    assert plugin['plugin'] == 'nav2_mppi_controller::MPPIController'
    assert plugin['vx_min'] == -.08 and plugin['vx_max'] == .10
    assert plugin['AckermannConstraints']['min_turning_r'] == .50
    assert params(slow, 'velocity_adapter')['mppi_forward'] == .10
    assert nav2_config(slow)['controller_server']['ros__parameters']['progress_checker']['movement_time_allowance'] == 5.
    assert 'escape_half_x_m' not in params(slow, 'goal_navigator')  # needs blocked_wait_s
    waiting = evaluate(**dict(mppi, resume_on_clear='true', blocked_wait_s='120.0'))
    options = params(waiting, 'goal_navigator')
    corner = [options['escape_half_x_m'], options['escape_half_y_m']]
    planned = nav2_config(waiting)['global_costmap']['global_costmap']['ros__parameters']['footprint']
    assert str(corner) in planned, (corner, planned)
    assert all(.1 < v < .5 for v in corner) and options['min_turn_radius_m'] >= .5
    # MPPI alone may use the planner's margin: it fails at once when no sample is free. Never less than the body.
    tight = nav2_config(evaluate(**dict(mppi, path_clearance='true', resume_on_clear='true', blocked_wait_s='120.0')))
    outlines = [yaml.safe_load(tight[k][k]['ros__parameters']['footprint'])[0] for k in ('local_costmap', 'global_costmap')]
    body = yaml.safe_load(Path(mppi['safety_config']).read_text())['/**']['ros__parameters']
    for i, key in enumerate(('length_m', 'width_m')):
        assert body[key]/2 < outlines[0][i] < body[key]/2+.02 < outlines[1][i], outlines
    # Wheel feedback overshoots the command in sharp turns; both limits leave room below the guard's.
    ceiling = yaml.safe_load((share/'config/safety_urdf.yaml').read_text())['/**']['ros__parameters']['max_angular_rps']
    assert plugin['wz_max']*1.68 <= ceiling + 1e-9
    assert params(slow, 'velocity_adapter')['max_angular_rps'] == plugin['wz_max']
    for invalid in [dict(nav_reverse_mps='.3'), dict(nav_speed_mps='.5'),
                    dict(directional_clearance='false'), dict(ackermann_maneuvers='false')]:
        try:
            evaluate(**{**mppi, **invalid})
            raise AssertionError('incompatible MPPI setup accepted')
        except ValueError:
            pass
    with TemporaryDirectory() as check:
        inactive = Path(check)/'standby.yaml'
        sample = yaml.safe_load(profile.read_text())
        sample['/**']['ros__parameters'].update(max_reverse_mps=.32, max_angular_rps=.5,
                                               stopping_model_confirmed=False, motion_enabled=False)
        inactive.write_text(yaml.safe_dump(sample))
        high = dict(mppi, safety_config=str(inactive), nav_speed_mps='.50', nav_reverse_mps='.30')
        for changes in (dict(with_guard='true'), dict(motion_enabled='true')):
            try:
                evaluate(**{**high, **changes})
                raise AssertionError('unconfirmed high speed with motion possible')
            except ValueError:
                pass
        loaded = evaluate(**high)
        plugin = nav2_config(loaded)['controller_server']['ros__parameters']['FollowPath']
        assert plugin['vx_max'] == .5 and plugin['vx_min'] == -.3
    geared = evaluate(**opts)
    assert params(geared, 'velocity_adapter')['nav_gears'] is True
    control = nav2_config(geared)['controller_server']['ros__parameters']
    assert control['speed_limit_topic'] == '/navigation/speed_limit'
    assert control['FollowPath']['desired_linear_vel'] == .5
    assert control['FollowPath']['min_approach_linear_velocity'] == .08
guard_overrides = params(nodes, 'guard')
assert guard_overrides['radar_required'] and guard_overrides['scan_frame'] == 'mid360_scan'
assert params(nodes, 'velocity_adapter')['output_topic'] == '/navigation/cmd_vel_request'
assert params(nodes, 'goal_navigator')['runtime_state_topic'] == '/robot/state'
assert params(nodes, 'goal_navigator')['odom_topic'] == '/navigation/lio_odom'
assert params(nodes, 'goal_navigator')['odom_timeout_s'] == 1.0
nodes = evaluate(**estimate)
assert params(nodes, 'guard')['resume_on_clear'] is False and params(nodes, 'goal_navigator')['blocked_wait_s'] == 0.
assert (params(nodes, 'mid360_scan')['body_length_m'], params(nodes, 'mid360_scan')['body_width_m']) == (.5, .5)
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

# Goal navigation on a saved map: URDF body, slow cruise, pause-and-resume.
urdf = {**estimate, 'safety_config': str(share/'config/safety_urdf.yaml')}
close = evaluate(**urdf, directional_clearance='true', nav_speed_mps='0.10', resume_on_clear='true',
                 blocked_wait_s='120.0')
config = nav2_config(close)
follow_path = config['controller_server']['ros__parameters']['FollowPath']
assert follow_path['desired_linear_vel'] == .1 and follow_path['min_approach_linear_velocity'] == .08
assert params(close, 'guard')['resume_on_clear'] is True
assert params(close, 'velocity_adapter')['hold_on_gap'] is True
assert params(nodes, 'velocity_adapter')['hold_on_gap'] is False
assert params(close, 'goal_navigator')['blocked_wait_s'] == 120.
assert 'resume_wait_s' not in params(close, 'goal_navigator')
# With the guard's path check, Nav2 plans with that check's body plus the scan sampling margin.
import ast
narrow = evaluate(**urdf, directional_clearance='true', path_clearance='true', nav_speed_mps='0.10',
                  resume_on_clear='true', blocked_wait_s='120.0')
half = [ast.literal_eval(nav2_config(n)['global_costmap']['global_costmap']['ros__parameters']['footprint'])[0]
        for n in (narrow, close)]
assert all(abs(a-b) < 1e-9 for a, b in zip(half[0], (.34/2+.05, .22/2+.05))) and half[1][1] > half[0][1], half
scan_body = params(close, 'mid360_scan')
assert (scan_body['body_length_m'], scan_body['body_width_m']) == (.34, .22)
for costmap in ('local_costmap', 'global_costmap'):
    c = config[costmap][costmap]['ros__parameters']
    assert c['obstacle_layer']['scan']['inf_is_valid'] is True
    x, y = yaml.safe_load(c['footprint'])[0]
    assert .2 < x < .25 and .15 < y < .2, (x, y)
for overrides in ({'nav_speed_mps': '0.2'}, {'resume_on_clear': 'true', 'lidar': 'n10p'}):
    try:
        evaluate(**{**urdf, **overrides})
        raise AssertionError(f'invalid close-quarters configuration accepted: {overrides}')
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
                                     mapping_zero_handoff='false', mapping_high_gear='false',
                                     motion_enabled='false', emergency_kws_required='true',
                                     directional_clearance='false', ignore_near_returns='false',
                                     ignore_scan_age='false', ignore_scan_timeout='false',
                                     resume_on_clear='false', manual_override='false', path_clearance='false',
                                     auto_resume='false')
standalone = params(guard_launch.start(context), 'guard')
for key in ('ignore_near_returns', 'ignore_scan_age', 'ignore_scan_timeout', 'mapping_zero_handoff', 'manual_override', 'path_clearance',
            'auto_resume'):
    assert standalone.pop(key) is False
assert standalone == guard_overrides
for mapping, gears in [('false', 'true'), ('true', 'false'), ('true', 'true')]:
    context.launch_configurations.update(mapping_zero_handoff=mapping, mapping_high_gear=gears)
    manual = params(guard_launch.start(context), 'guard')
    if mapping == gears == 'true':
        assert manual['external_max_linear_mps'] == .50 and manual['external_max_reverse_mps'] == .30
    else:
        assert 'external_max_linear_mps' not in manual and 'external_max_reverse_mps' not in manual
context.launch_configurations.update(mapping_zero_handoff='false', mapping_high_gear='false')
context.launch_configurations['manual_override'] = 'true'
assert params(guard_launch.start(context), 'guard')['manual_override'] is True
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
