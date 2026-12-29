import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts/webots'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_ws/src/navigation_bringup'))
from crossing import Crossing
from metrics import clearance
from vehicle import parameters, replace


def scan(t, angle, radius=.48):
    stamp = NS(sec=int(t), nanosec=round((t-int(t))*1e9))
    ranges = [math.inf]*360
    for i in range(angle-5, angle+6):
        ranges[180+i] = radius
    return NS(header=NS(frame_id='mid360_scan', stamp=stamp), ranges=ranges, angle_min=-math.pi,
              angle_increment=math.pi/180, range_min=.1, range_max=10.)


@pytest.mark.parametrize('sign', [-1, 1])
def test_yield_needs_fresh_command_after_crossing(sign):
    gate = Crossing(parameters())
    pose = (0., 0., 0.)
    gate.observe(scan(1., 40*sign), pose)
    gate.observe(scan(1.2, 35*sign), pose)
    gate.observe(scan(1.32, 30*sign), pose)
    assert gate.limit(1.33, 1.32, .1, .1) == (0., 0.)
    assert gate.reason == 'crossing'
    gate.observe(scan(1.5, 55, 1.5), pose)
    gate.observe(scan(1.7, 55, 1.5), pose)
    assert gate.limit(1.7, 1.32, .1, 0.) == (0., 0.)
    assert gate.limit(1.71, 1.71, .1, 0.) == (.1, 0.)


def test_static_objects_and_ego_turn_do_not_trigger_yield():
    gate = Crossing(parameters())
    gate.observe(scan(1., 30), (0., 0., 0.))
    gate.observe(scan(1.16, 25), (0., 0., math.radians(5)))
    gate.observe(scan(1.32, 20), (0., 0., math.radians(10)))
    assert gate.limit(1.33, 1.32, .1, .04) == (.1, .04)
    assert gate.limit(1.8, 1.8, .1, .04) == (0., 0.)


def test_invalid_or_replayed_scan_never_releases_command():
    gate = Crossing(parameters())
    gate.observe(scan(2., 10), (0., 0., 0.))
    gate.observe(scan(1., 0), (0., 0., 0.))
    assert gate.stamp == 2.
    bad = scan(2.1, 0)
    bad.header.frame_id = 'map'
    gate.observe(bad, (0., 0., 0.))
    assert gate.limit(2.1, 2.1, .1, 0.) == (0., 0.)


def test_low_speed_coast_and_footprint():
    profile = parameters()
    assert profile['footprint'][0] == [.327, .1465]
    assert profile['footprint'][2] == [-.083, -.1465]
    assert .1037**2/(2*profile['coast_decel']) == pytest.approx(.047, abs=.0001)
    with pytest.raises(ValueError):
        replace('unknown template', 'wheel', 'new wheel')


def test_crossing_distance():
    g = parameters()['geometry']
    p = dict(x=1., y=0., yaw=0., t=8+.91/.18)
    assert clearance(p, g) == pytest.approx(1.55-.16-1-.247)
    assert clearance(dict(p, x=1.2), g) == 0.
    assert clearance(dict(p, yaw=math.pi/2), g) == pytest.approx(.39-.0915)


def test_partial_occlusion_with_stationary_edge_is_not_crossing():
    gate = Crossing(parameters())
    pose = (0., 0., 0.)
    for t in (1., 1.16):
        msg = scan(t, 10)
        for i in range(196, 214):
            msg.ranges[i] = .48
        gate.observe(msg, pose)
    gate.observe(scan(1.32, 10), pose)
    assert gate.limit(1.33, 1.32, .1, .04) == (.1, .04)


def test_moving_block_stays_in_lane_and_crossing_clears():
    from moving_box import lateral
    assert lateral(0, 'block') == -.91
    assert lateral(6, 'block') == pytest.approx(-.19)
    assert lateral(8, 'block') == lateral(100, 'block') == 0
    assert lateral(100, 'crossing') == pytest.approx(.47)
    p = dict(x=1.55, y=0, yaw=0, t=18)
    assert clearance(p, parameters()['geometry'], 'block') == 0
    assert clearance(p, parameters()['geometry'], 'crossing') > .20


def test_display_only_selected_map_trajectory_while_fresh():
    from telemetry import Paths
    view = Paths.__new__(Paths)
    view.node = NS(state=-1, sim_time=5.)
    pose = NS(position=NS(x=1., y=2.))
    view.global_path(NS(header=NS(frame_id='map'), poses=[NS(pose=pose)]))

    def marker(frame='map', ns='Optimal Trajectory', action=0):
        return NS(header=NS(frame_id=frame), ns=ns, pose=pose, action=action)

    view.local_path(NS(markers=[marker('odom'), marker(ns='Candidate Trajectories'),
                                marker(action=2), marker()]))
    assert view.snapshot()['optimal'] == [[1., 2.]]
    view.node.sim_time += .25
    assert view.snapshot()['optimal'] == []
    assert view.snapshot()['plan'] == [[1., 2.]]
    view.node.state = 4
    assert not view.snapshot()['plan']


def test_plan_cusp_measure_ignores_duplicate_waypoints():
    from metrics import cusps
    assert cusps([[0, 0], [1, 0], [1, 0], [.9, .01], [1.1, .02]]) == 2
    assert cusps([[0, 0], [1, .1], [2, .3]]) == 0


def test_smacturn_experiment_is_opt_in():
    from configure import render
    source = ('xyz=[.031657,0.,.224981]\n'
              '[[.32,.15],[.32,-.15],[-.08,-.15],[-.08,.15]]\n'
              'change_penalty=.15, cost_penalty=3.0')
    original = render(source, parameters(), False)
    experimental = render(source, parameters(), False, simple_turns=True)
    assert 'change_penalty=.15' in original
    assert experimental == original.replace('change_penalty=.15', 'change_penalty=2.0')


def test_spatial_speed_plan_accelerates_brakes_and_stops():
    from cruise import speed_profile, sample, MAX_SPEED, ACCEL
    plan = [(x/10, 0.) for x in range(41)]
    curve, _ = speed_profile((0., 0., 0.), plan[-1], plan, math.inf, .114, 0.)
    assert curve[0] == (0., 0.) and curve[-1] == (4., 0.)
    assert max(v for _, v in curve) == MAX_SPEED
    assert len(set(round(v, 3) for _, v in curve)) > 10
    for (s, v), (t, u) in zip(curve, curve[1:]):
        accel = (u*u-v*v)/(2*(t-s))
        assert -.114001 <= accel <= ACCEL+.00001
    assert 0 < sample(curve, .05) < sample(curve, .1)
    assert sample(curve, 4.) == 0.


def test_spatial_speed_profile_anticipates_bends_obstacles_and_direction_changes():
    from cruise import speed_profile, sample
    straight = [(x/10, 0.) for x in range(41)]
    bent = straight[:8] + [(.7, y/10) for y in range(1, 31)]
    pose = (0., 0., 0.)
    curve, reason = speed_profile(pose, bent[-1], bent, math.inf, .114, .5)
    assert reason == 'turn'
    assert sample(curve, .2) < .5
    blocked, reason = speed_profile(pose, straight[-1], straight, .5, .114, .5)
    assert reason == 'obstacle'
    assert sample(blocked, .25) < .2
    changed, _ = speed_profile(pose, straight[-1], straight[:8]+straight[5:], math.inf, .114, .4)
    assert changed[-1] == (.7, 0.)
    assert not speed_profile(None, straight[-1], straight, .5, .114, .5)[0]


def test_profile_rejects_large_path_departure_and_nonfinite_feedback():
    from cruise import speed_profile
    path = [(0., 0.), (1., 0.), (2., 0.)]
    for pose in ((1., .6, 0.), (math.nan, 0., 0.)):
        assert speed_profile(pose, path[-1], path, 3., .114, .4) == ([], 'waiting')


def test_side_cluster_reserves_room_before_velocity_estimate():
    gate = Crossing(parameters())
    gate.observe(scan(1., -35, 1.3), (0., 0., 0.))
    assert 0 < gate.clearance < 1.
    assert gate.reason is None


def test_cruise_never_boosts_or_restarts_a_stopped_request():
    from cruise import Cruise
    c = Cruise.__new__(Cruise)
    c.msg = NS
    c.publisher = NS(publish=lambda msg: None)
    c.decel, c.speed, c.accel, c.cap, c.sent, c.time = .114, .2, .3, .5, 0., 1.
    n = NS(sim_time=1.032, crossing=NS(stamp=1., clearance=4.), state=-1,
           target=NS(pose=NS(position=NS(x=3., y=0.))),
           estimate=(0., 0., 0.), display_paths=NS(plan=[(0., 0.), (1., 0.), (3., 0.)]))
    assert c.apply(n, .035, 0.) == (.035, 0.)
    assert c.apply(n, 0., 0.) == (0., 0.)
    n.sim_time += .5
    assert c.apply(n, .5, .2) == (0., 0.)
    n.crossing.stamp = n.sim_time
    n.estimate = (1., 1., 0.)
    assert c.apply(n, .4, .1) == (0., 0.)


def test_known_wall_only_exempts_extra_side_margin():
    pose = (0., 0., 0.)
    gate = Crossing(parameters())
    info = NS(origin=NS(position=NS(x=-3., y=-3.)), width=120, height=120, resolution=.05)
    grid = NS(map_info=info, map_data=[100]*14400)
    gate.observe(scan(1., -35, 1.3), pose, grid)
    assert math.isinf(gate.clearance)
    gate.observe(scan(1.2, 0, .6), pose, grid)
    assert gate.clearance < .4
    grid.map_data = [0]*14400
    gate.observe(scan(1.4, -35, 1.3), pose, grid)
    assert gate.clearance < 1.


def test_reverse_prefix_ends_at_gear_change_not_at_last_point():
    from cruise import reverse_leg
    path = [(1., 0.), (.8, 0.), (.7, 0.), (.8, -.02), (2., -.3)]
    assert reverse_leg((.95, 0., 0.), path) == pytest.approx(.25)
    assert reverse_leg((.69, 0., 0.), path) == 0
    assert reverse_leg((1., 0., 0.), path[2:]) == 0
    assert reverse_leg((0., 0., 0.), []) == 0


def test_active_reverse_segment_does_not_raise_forward_limit_or_replay_veto():
    from cruise import Cruise
    c = Cruise.__new__(Cruise)
    published = []
    c.msg = NS
    c.publisher = NS(publish=published.append)
    c.decel, c.speed, c.accel, c.cap, c.sent, c.time = .114, .2, .3, .5, 0., 1.
    paths = NS(plan=[(1., 0.), (.7, 0.), (2., 0.)], segment=[(1., 0.), (.7, 0.)], segment_at=1.)
    n = NS(sim_time=1.032, crossing=NS(stamp=1., clearance=4.), state=-1,
           target=NS(pose=NS(position=NS(x=2., y=0.))), estimate=(1., 0., 0.), display_paths=paths)
    assert c.apply(n, .4, 0.)[0] <= .1
    assert published[-1].speed_limit == .5 and c.reversing
    assert c.apply(n, -.07, 0.) == (-.07, 0.)
    n.local_grid = object()
    n.local_grid_fresh = lambda: True
    assert c.apply(n, -.30, .30, lambda *a, **kw: False) == (-.08, .08)
    paths.segment[-1] = (.5, 0.)
    assert c.apply(n, -.30, .30, lambda *a, **kw: True) == (-.30, .30)
    n.local_grid_fresh = lambda: False
    assert c.apply(n, -.30, .30, lambda *a, **kw: True) == (-.08, .08)
    assert c.apply(n, 0., 0.) == (0., 0.)
    n.sim_time = 1.26
    c.apply(n, 0., 0.)
    assert not c.reversing and published[-1].speed_limit == .1
    n.sim_time = 1.4
    assert c.apply(n, -.08, .05) == (0., 0.)


def test_drop_window_excludes_changes_over_half_a_second():
    from metrics import transients
    trace = [dict(t=t, speed=v, v=v) for t, v in [(0., .5), (.4, .3), (.6, .2), (.95, -.05)]]
    assert transients(trace)['max_speed_drop_500ms'] == pytest.approx(.2)
    assert transients(trace)['max_command_drop'] == pytest.approx(.2)


def test_live_history_never_exposes_partial_write(tmp_path):
    from watch import frames
    log = tmp_path / 'display.jsonl'
    log.write_bytes(b'{"time":1}\n{"time":2}\n{"time":')
    assert frames(log) == b'{"time":2}'
    assert frames(log, history=True) == b'[{"time":1},{"time":2}]'
    log.write_bytes(b'{"time":')
    assert frames(log, history=True) == b'[]'



def test_reverse_taper():
    from cruise import reverse_limit
    assert reverse_limit(.5, True) == .30
    assert .08 < reverse_limit(.15, True) < .30
    assert reverse_limit(.06, True) == reverse_limit(.5, False) == .08


def test_corridor_scenes_use_packaged_inputs(tmp_path, monkeypatch):
    """Generate real Webots worlds without a previous run or the vendor workspace."""
    import json
    import runpy

    root = Path(__file__).resolve().parents[1]
    scene = runpy.run_path(str(root / 'scripts/webots/scene.py'))
    monkeypatch.delenv('WHEELTEC_MESH_DIR', raising=False)
    model = scene['prepare_vehicle'].prepare(tmp_path / 'protos')
    out = tmp_path / 'corridor'
    controller = out / 'controllers/benchmark'
    reference = None
    for scenario, count in [('empty', 0), ('chair', 5), ('corner', 1),
                            ('crossing', 1), ('block', 1), ('narrow', 2)]:
        dynamic = scenario == 'block'
        monkeypatch.setenv('WEBOTS_SCENARIO', scenario)
        monkeypatch.setenv('WEBOTS_SPEED', 'dynamic' if dynamic else 'fixed')
        scene['build'](out, model)
        world = (out / 'worlds/roscar.wbt').read_text()
        assert world.count('DEF BOX_') == count
        for marker in ('CAR_INDICATOR', 'PICK_CURSOR', 'SELECTED_GOAL', 'FOLLOW_VIEW'):
            assert f'DEF {marker} ' in world
        config = json.loads((controller / 'scene.json').read_text())
        assert config['scenario'] == scenario and len(config['boxes']) == count
        proto = (out / 'measured/MiniAkmMid360.proto').read_text()
        assert proto.count('maxVelocity 18.0' if dynamic else 'maxVelocity 15.0') == 4
        # Physical trial obstacles must never leak into the localization reference.
        cloud = (out / 'scene.pcd').read_bytes()
        if reference is None:
            reference = cloud
            header, data = cloud.split(b'DATA binary\n')
            assert len(data) == 12 * int(header.split(b'POINTS ')[1]) > 0
        assert cloud == reference
    assert (out / 'measured/meshes').resolve() == model / 'meshes'
    assert '/*WALLS*/[]' not in (controller / 'live.html').read_text()
    for module in ('benchmark.py', 'moving_box.py', 'minimap.py', 'pick_goal.py', 'sim_mid360.py'):
        compile((controller / module).read_text(), module, 'exec')
    panel = runpy.run_path(str(controller / 'minimap.py'))['MiniMap'](out / 'map.yaml')
    panel.update([0., 0., 0.], None, 0, 'Ready', True, False)
    assert panel.send_goal([3.1, 0.]) is None
    assert panel.take_command() == ([3.1, 0.], False)


@pytest.mark.parametrize('adaptive', [False, True])
def test_corridor_launch_uses_project_config(tmp_path, monkeypatch, adaptive):
    """Render the isolated install tree, without importing ROS or changing its source."""
    import shutil
    import subprocess
    import yaml
    from configure import render

    root = Path(__file__).resolve().parents[1]
    sim = root / 'simulation/webots'
    source = root / 'ros2_ws/src/navigation_bringup'
    profile = parameters()
    script = render((sim / 'run_nav2.sh').read_text(), profile, adaptive)
    for file in ('config/nav2.yaml', 'config/point_lio_mid360.yaml', 'config/mid360_estimate.yaml',
                 'launch/navigation.launch.py'):
        (tmp_path / file).parent.mkdir(exist_ok=True)
        shutil.copyfile(source / file, tmp_path / file)
    map_path = root / 'simulation/maps/legacy/map_20261211_181052_final.yaml'
    monkeypatch.setenv('WEBOTS_MAP_FILE', str(map_path))
    monkeypatch.setenv('WEBOTS_CONFIG_DIR', str(tmp_path))
    # Run just the configuration step. The other heredoc requires live Humble message support.
    configure = script.rsplit("<<'PY'\n", 1)[1].split('\nPY\n', 1)[0]
    subprocess.run([sys.executable, '-B', '-', str(tmp_path), '0 0 0'], input=configure, text=True, check=True)
    params = yaml.safe_load((tmp_path / 'config/nav2.yaml').read_text())
    assert params['map_server']['ros__parameters']['yaml_filename'] == str(map_path)
    controller = params['controller_server']['ros__parameters']
    assert controller['use_sim_time'] is True
    assert controller['failure_tolerance'] == (1.5 if adaptive else .7)
    assert str(profile['footprint']) in (tmp_path / 'launch/navigation.launch.py').read_text()
    mount = yaml.safe_load((tmp_path / 'webots_mid360.yaml').read_text())['mount']
    assert mount['xyz'] == profile['geometry']['lidar_xyz_from_rear_m']
