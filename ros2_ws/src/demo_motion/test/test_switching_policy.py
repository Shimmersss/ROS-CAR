import pytest
from demo_motion.runtime import validate_mode
from demo_motion.switching import plan


def test_navigation_is_planned_and_accepted_by_the_runtime():
    assert plan(None, 'NAVIGATION').module == 'NAVIGATION'
    assert validate_mode('NAVIGATION') == 'NAVIGATION'


def test_follow_to_navigation_swaps_module_and_guard_in_order():
    p = plan('PERCEPTION', 'NAVIGATION')
    assert p.guard == 'lidar' and p.source == 'navigation'
    assert p.steps == ('zero_and_stop', 'stop_module', 'stop_guard', 'start_guard:lidar',
                       'start_module:NAVIGATION', 'arm:EXTERNAL')
    p = plan('NAVIGATION', 'FOLLOW')
    assert p.steps == ('zero_and_stop', 'stop_module', 'stop_guard', 'start_guard:camera',
                       'start_module:PERCEPTION', 'claim_owner', 'arm:FOLLOW')


@pytest.mark.parametrize('module', ['PERCEPTION', 'NAVIGATION'])
def test_gamepad_takeover_keeps_the_module_and_guard(module):
    p = plan(module, 'ROS_CONTROL')
    assert p.module == module and p.source == 'manual'
    assert p.steps == ('zero_and_stop', 'arm:EXTERNAL')


def test_hand_back_after_takeover_restarts_nothing():
    assert plan('NAVIGATION', 'NAVIGATION').steps == ('zero_and_stop', 'arm:EXTERNAL')
    assert plan('PERCEPTION', 'FOLLOW').steps == ('zero_and_stop', 'claim_owner', 'arm:FOLLOW')


@pytest.mark.parametrize('module', ['RELATIVE', 'TONGUE', 'PCB'])
def test_takeover_from_task_modules_stops_them_as_today(module):
    p = plan(module, 'ROS_CONTROL')
    assert p.module is None and p.steps == ('zero_and_stop', 'stop_module', 'arm:EXTERNAL')


def test_plain_stop_keeps_only_the_navigation_stack():
    assert plan('NAVIGATION', 'IDLE', stop=True).steps == ('zero_and_stop',)
    assert plan('NAVIGATION', 'IDLE', stop=True).guard == 'lidar'
    assert plan('PERCEPTION', 'IDLE', stop=True).steps == ('zero_and_stop', 'stop_module')
    # Explicit IDLE unloads navigation and returns to the camera guard.
    assert plan('NAVIGATION', 'IDLE').steps == ('zero_and_stop', 'stop_module', 'stop_guard',
                                                'start_guard:camera')


def test_guard_stop_always_precedes_guard_start_and_module_start():
    modules = [None, 'PERCEPTION', 'NAVIGATION', 'RELATIVE', 'FACE']
    modes = ['IDLE', 'FOLLOW', 'PERCEPTION', 'NAVIGATION', 'ROS_CONTROL', 'RELATIVE', 'PCB']
    for current in modules:
        for mode in modes:
            steps = list(plan(current, mode).steps)
            assert steps[0] == 'zero_and_stop'
            if any(s.startswith('start_guard') for s in steps):
                g = next(i for i, s in enumerate(steps) if s.startswith('start_guard'))
                assert steps[g-1] == 'stop_guard'
                assert all(i > g for i, s in enumerate(steps) if s.startswith('start_module'))
            arms = [i for i, s in enumerate(steps) if s.startswith('arm:')]
            assert arms in ([], [len(steps)-1])  # arming is always last


def test_invalid_requests():
    with pytest.raises(ValueError):
        plan(None, 'DRIVE')
    with pytest.raises(ValueError):
        plan('LASER', 'IDLE')
    with pytest.raises(ValueError):
        plan('NAVIGATION', 'FOLLOW', stop=True)


def test_manual_after_stopped_navigation_keeps_lidar():
    stopped = plan('NAVIGATION', 'IDLE', stop=True)
    takeover = plan(stopped.module, 'ROS_CONTROL', current_guard=stopped.guard)
    assert takeover.module == 'NAVIGATION' and takeover.guard == 'lidar'
    assert takeover.steps == ('zero_and_stop', 'arm:EXTERNAL')


def test_explicit_idle_can_retry_guard_swap_after_module_is_gone():
    assert plan(None, 'IDLE', current_guard='lidar').steps == (
        'zero_and_stop', 'stop_guard', 'start_guard:camera')
    with pytest.raises(ValueError, match='unknown_guard_profile'):
        plan(None, 'IDLE', current_guard='invalid')


def test_fresh_navigation_stack_without_motion():
    p = plan('NAVIGATION', 'IDLE', restart_navigation=True)
    assert p.steps == ('zero_and_stop', 'stop_module', 'start_module:NAVIGATION')
    assert p.source == 'none' and p.guard == 'lidar'
    assert plan(None, 'IDLE', restart_navigation=True).steps == (
        'zero_and_stop', 'stop_guard', 'start_guard:lidar', 'start_module:NAVIGATION')
    assert plan('PERCEPTION', 'IDLE', restart_navigation=True).steps == (
        'zero_and_stop', 'stop_module', 'stop_guard', 'start_guard:lidar', 'start_module:NAVIGATION')
    for target in ('NAVIGATION', 'ROS_CONTROL', 'FOLLOW'):
        with pytest.raises(ValueError):
            plan('NAVIGATION', target, restart_navigation=True)


def test_mapping_profile_remains_for_takeover_but_not_localization():
    for module, guard in ((None, 'camera'), ('NAVIGATION', 'lidar')):
        p = plan(module, 'IDLE', current_guard=guard, restart_navigation=True, new_map=True)
        assert p.guard == 'mapping'
        assert p.steps[-3:] == ('stop_guard', 'start_guard:mapping', 'start_module:NAVIGATION')
    assert plan('NAVIGATION', 'ROS_CONTROL', current_guard='mapping').steps == (
        'zero_and_stop', 'arm:EXTERNAL')
    assert plan('NAVIGATION', 'IDLE', current_guard='mapping', stop=True).steps == ('zero_and_stop',)
    assert plan('NAVIGATION', 'IDLE', current_guard='mapping', restart_navigation=True).steps == (
        'zero_and_stop', 'stop_module', 'stop_guard', 'start_guard:lidar', 'start_module:NAVIGATION')
    with pytest.raises(ValueError):
        plan(None, 'ROS_CONTROL', new_map=True)


def test_loading_navigation_keeps_a_running_module():
    assert plan('NAVIGATION', 'IDLE', load_navigation=True).steps == ('zero_and_stop',)
    p = plan(None, 'IDLE', load_navigation=True)
    assert p.source == 'none' and p.steps == (
        'zero_and_stop', 'stop_guard', 'start_guard:lidar', 'start_module:NAVIGATION')
    for bad in (dict(target_mode='NAVIGATION'), dict(target_mode='IDLE', stop=True),
                dict(target_mode='IDLE', restart_navigation=True),
                dict(target_mode='IDLE', current_guard='mapping')):
        with pytest.raises(ValueError):
            plan('NAVIGATION', load_navigation=True, **bad)
