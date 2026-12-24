from roscar_api.phases import PhaseTransitions, OWNER_TEXT


def test_owner_announces_transitions_once_and_allows_new_owner():
    phases = PhaseTransitions(owner_loss_delay_s=0)
    sequence = [('UNCLAIMED', 'ready'), ('TRACKING', 'claimed'), ('LOST', 'lost'),
                ('TRACKING', 'returned'), ('LOST', 'lost'), ('UNCLAIMED', 'expired'),
                ('TRACKING', 'claimed')]
    for number, (state, event) in enumerate(sequence):
        assert phases.owner(state, event, number) == OWNER_TEXT[event]
        assert phases.owner(state, event, number) is None
    assert all(len(text) <= 14 for text in OWNER_TEXT.values())


def test_brief_owner_loss_and_return_are_silent_but_sustained_loss_is_announced():
    phases = PhaseTransitions()
    assert phases.owner('TRACKING', 'claimed', 1, now=0) == OWNER_TEXT['claimed']
    assert phases.owner('LOST', 'lost', 2, now=1) is None
    assert phases.owner('LOST', 'lost', 2, now=1.49) is None
    assert phases.owner('TRACKING', 'returned', 3, now=1.49) is None
    assert phases.owner('LOST', 'lost', 4, now=2) is None
    assert phases.owner('LOST', 'lost', 4, now=2.5) == OWNER_TEXT['lost']
    assert phases.owner('LOST', 'lost', 4, now=3) is None
    assert phases.owner('TRACKING', 'returned', 5, now=3.1) == OWNER_TEXT['returned']
    assert phases.owner('TRACKING', 'returned', 5, now=3.2) is None


def test_expiry_and_release_are_immediate_and_reset_loss_announcement():
    phases = PhaseTransitions()
    assert phases.owner('LOST', 'lost', 1, now=0) is None
    assert phases.owner('LOST', 'lost', 1, now=.5) == OWNER_TEXT['lost']
    assert phases.owner('UNCLAIMED', 'expired', 2, now=10) == OWNER_TEXT['expired']
    assert phases.owner('TRACKING', 'claimed', 3, now=10.1) == OWNER_TEXT['claimed']
    assert phases.owner('LOST', 'lost', 4, now=11) is None
    assert phases.owner('UNCLAIMED', 'released', 5, now=11.1) == OWNER_TEXT['released']
    assert phases.owner('LOST', 'lost', 6, now=12) is None
    assert phases.owner('LOST', 'lost', 6, now=12.49) is None
    assert phases.owner('LOST', 'lost', 6, now=12.5) == OWNER_TEXT['lost']


def test_follow_does_not_repeat_during_target_recovery_and_stop_is_announced():
    phases = PhaseTransitions()
    armed = dict(command_mode='FOLLOW', authority_state='ARMED_FOLLOW')
    assert phases.control(armed) == '开始跟随'
    assert phases.control(armed) is None
    assert phases.control(dict(command_mode='FOLLOW', authority_state='FAULT', last_fault='target_invalid')) is None
    assert phases.control(armed) is None
    assert phases.control(dict(command_mode='IDLE', authority_state='DISARMED')) == '跟随已暂停'
    assert phases.control(armed) == '开始跟随'
    assert phases.control(dict(command_mode='IDLE', authority_state='ESTOP')) == '已紧急制动'


def test_latch_resets_are_announced_once():
    phases = PhaseTransitions()
    assert phases.control(dict(command_mode='IDLE', authority_state='ESTOP')) == '已紧急制动'
    reset = dict(command_mode='IDLE', authority_state='DISARMED', authority_reason='estop_reset_disarmed')
    assert phases.control(reset) == '急停已解除'
    assert phases.control(reset) is None
    assert phases.control(dict(command_mode='FOLLOW', authority_state='FAULT', last_fault='request_timeout')) == '跟随暂停，请检查'
    assert phases.control(dict(command_mode='IDLE', authority_state='DISARMED',
                               authority_reason='fault_reset_disarmed')) == '故障已复位'
    # A plain stop is not a reset.
    assert phases.control(dict(command_mode='FOLLOW', authority_state='ARMED_FOLLOW')) == '开始跟随'
    assert phases.control(dict(command_mode='IDLE', authority_state='DISARMED',
                               authority_reason='operator_stop')) == '跟随已暂停'


def test_unarmed_follow_guard_start_is_not_a_pause():
    phases = PhaseTransitions()
    assert phases.control(dict(command_mode='FOLLOW', authority_state='DISARMED')) is None
    assert phases.control(dict(command_mode='IDLE', authority_state='DISARMED')) is None


def test_fall_stage_edges_not_ids_or_invalid_gaps_control_repeated_speech():
    from roscar_api.phases import FallTransitions,FALL_TEXT
    falls=FallTransitions()
    assert falls.update(True,1,now=0)==FALL_TEXT[1]
    assert falls.update(True,1,now=.1) is None
    assert falls.update(True,2,now=.2)==FALL_TEXT[2]
    assert falls.update(False,0,now=4) is None
    assert falls.update(True,2,now=5) is None
    assert falls.update(True,1,now=6) is None
    assert falls.update(True,0,now=7) is None
    assert falls.update(True,0,now=8.9) is None
    assert falls.update(True,2,now=8.95) is None  # brief zero was not recovery
    falls.update(True,0,now=10)
    falls.update(False,0,now=11)
    falls.update(True,0,now=12)
    assert falls.update(True,2,now=13) is None
    falls.update(True,0,now=14)
    falls.update(True,0,now=16)
    assert falls.update(True,2,now=16.1)==FALL_TEXT[2]


def _runtime(phases, *states, estop=False):
    """Feed /robot/state dicts (with heartbeat repeats) and collect announcements."""
    spoken = []
    for generation, mode, phase, detail, module in states:
        state = dict(generation=generation, mode=mode, phase=phase, detail=detail, module=module)
        for _ in range(3):  # 20 Hz heartbeats must not repeat speech
            text = phases.update(state, estop=estop)
            if text:
                spoken.append(text)
    return spoken


def test_runtime_navigation_load_takeover_handback_and_stop():
    from roscar_api.phases import RuntimeTransitions
    phases = RuntimeTransitions()
    assert _runtime(phases, (0, 'IDLE', 'BOOTING', '', None), (0, 'IDLE', 'STOPPING', '', None),
                    (0, 'IDLE', 'IDLE', '', None)) == []
    # LB+Y: guard swap and navigation load, then ready.
    assert _runtime(phases, (1, 'IDLE', 'STOPPING', '', None), (1, 'NAVIGATION', 'STARTING', '', None),
                    (1, 'NAVIGATION', 'ACTIVE', 'ready', 'NAVIGATION')) == ['正在加载导航，请稍候', '导航已就绪']
    # LB+START keeps the module: immediate takeover, no loading message.
    assert _runtime(phases, (2, 'NAVIGATION', 'STOPPING', 'ready', 'NAVIGATION'),
                    (2, 'ROS_CONTROL', 'STARTING', 'ready', 'NAVIGATION'),
                    (2, 'ROS_CONTROL', 'ACTIVE', 'ready', 'NAVIGATION')) == ['手柄已接管']
    # LB+Y hands back without reloading.
    assert _runtime(phases, (3, 'ROS_CONTROL', 'STOPPING', 'ready', 'NAVIGATION'),
                    (3, 'NAVIGATION', 'STARTING', 'ready', 'NAVIGATION'),
                    (3, 'NAVIGATION', 'ACTIVE', 'ready', 'NAVIGATION')) == ['导航已就绪']
    # B keeps the navigation module and stops once; the reason arrives after IDLE.
    assert _runtime(phases, (4, 'NAVIGATION', 'STOPPING', 'ready', 'NAVIGATION'),
                    (4, 'IDLE', 'STOPPING', 'ready', 'NAVIGATION'), (4, 'IDLE', 'IDLE', '', 'NAVIGATION'),
                    (4, 'IDLE', 'IDLE', 'stopped', 'NAVIGATION')) == ['已停车']


def test_runtime_failed_start_announces_reason_once():
    from roscar_api.phases import RuntimeTransitions
    phases = RuntimeTransitions()
    assert _runtime(phases, (1, 'IDLE', 'STOPPING', '', None), (1, 'NAVIGATION', 'STARTING', '', None),
                    (1, 'IDLE', 'STOPPING', '', 'NAVIGATION'), (1, 'IDLE', 'IDLE', '', 'NAVIGATION'),
                    (1, 'IDLE', 'IDLE', 'motion_not_ready:obstacle_in_stopping_envelope', 'NAVIGATION')) == [
        '正在加载导航，请稍候', '导航启动失败，周围太近，请移到空旷处']
    assert _runtime(phases, (2, 'IDLE', 'STOPPING', '', 'NAVIGATION'), (2, 'ROS_CONTROL', 'STARTING', '', 'NAVIGATION'),
                    (2, 'IDLE', 'IDLE', '', 'NAVIGATION'), (2, 'IDLE', 'IDLE', 'authorize_failed:estop_latched', 'NAVIGATION')) == [
        '手柄接管失败，请先解除急停']
    # Real board 2026-12-04: the guard's latched refusal while ESTOP or FAULT is latched.
    latched = 'Explicit reset required before selecting a mode'
    assert _runtime(phases, (5, 'NAVIGATION', 'STARTING', '', None), (5, 'IDLE', 'IDLE', latched, 'NAVIGATION'),
                    estop=True) == ['正在加载导航，请稍候', '导航启动失败，请先解除急停']
    assert _runtime(phases, (6, 'ROS_CONTROL', 'STARTING', '', 'NAVIGATION'),
                    (6, 'IDLE', 'IDLE', latched, 'NAVIGATION')) == ['手柄接管失败，请先复位故障']
    # A stop after a failed start is not reported as a stop of a running mode.
    assert _runtime(phases, (3, 'IDLE', 'STOPPING', '', 'NAVIGATION'), (3, 'IDLE', 'IDLE', 'stopped', 'NAVIGATION')) == []


def test_runtime_leaves_follow_and_estop_to_the_guard_announcements():
    from roscar_api.phases import RuntimeTransitions
    phases = RuntimeTransitions()
    assert _runtime(phases, (1, 'FOLLOW', 'STARTING', '', None),
                    (1, 'FOLLOW', 'ACTIVE', 'ready', 'PERCEPTION')) == ['正在加载跟随，请稍候']
    assert _runtime(phases, (2, 'FOLLOW', 'STOPPING', 'ready', 'PERCEPTION'),
                    (2, 'IDLE', 'IDLE', 'stopped', None)) == []  # guard says 跟随已暂停
    _runtime(phases, (3, 'NAVIGATION', 'STARTING', '', None), (3, 'NAVIGATION', 'ACTIVE', 'ready', 'NAVIGATION'))
    assert _runtime(phases, (4, 'NAVIGATION', 'STOPPING', 'ready', 'NAVIGATION'),
                    (4, 'IDLE', 'IDLE', '', 'NAVIGATION'), estop=True) == []  # guard says 已紧急制动
    assert _runtime(phases, (5, 'IDLE', 'ERROR', 'guard_lost_or_conflict', None)) == ['运动保护异常，已停车，请检查']


def test_map_save_outcomes_are_short_and_distinct():
    from roscar_api.phases import map_save_text
    texts = [map_save_text(dict(ok=True, message='x')), map_save_text(dict(ok=False, message='unavailable')),
             map_save_text(dict(ok=False, message='Save failed: disk'))]
    assert texts == ['地图已保存', '没有在建图，无法保存', '地图保存失败']
    assert map_save_text({}) == '地图保存失败'


def test_restart_suppresses_only_planned_guard_loss(monkeypatch):
    from subprocess import CompletedProcess, TimeoutExpired
    from roscar_api import phases
    error = (1, 'IDLE', 'ERROR', 'guard_lost_or_conflict', None)
    warning = ['运动保护异常，已停车，请检查']
    for row, expected in [
        ('42 roscar-robot.service restart waiting', []),
        ('42 roscar-robot.service stop running', []),
        ('42 roscar-robot.service start running', warning),
        ('42 roscar-demo-guard.service stop running', warning),
        ('', warning),
    ]:
        monkeypatch.setattr(phases.subprocess, 'run', lambda *a, **kw: CompletedProcess([], 0, row))
        assert _runtime(phases.RuntimeTransitions(), error, error) == expected
        assert _runtime(phases.RuntimeTransitions(), (2, 'IDLE', 'ERROR', 'guard_unavailable', None)) == warning

    def timeout(*args, **kwargs):
        raise TimeoutExpired('systemctl', .5)

    monkeypatch.setattr(phases.subprocess, 'run', timeout)
    assert _runtime(phases.RuntimeTransitions(), error) == warning


def test_navigation_without_a_position_says_what_to_do():
    from roscar_api.phases import RuntimeTransitions
    state = dict(generation=1, mode='IDLE', phase='IDLE', detail='relocalization_required')
    assert RuntimeTransitions().update(state) == '还没有定位，请先在网页上指定位置'
    assert '失败' in RuntimeTransitions().update(dict(state, detail='relocalization_failed:x'))
