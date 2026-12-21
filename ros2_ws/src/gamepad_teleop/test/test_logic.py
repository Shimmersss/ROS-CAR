import math

import pytest

from gamepad_teleop.logic import GamepadConfig, TeleopLogic, shape, slew

AXES0 = [0., 0., 1., 0., 0., 1., 0., 0.]


def joy(axes=None, **pressed):
    names = {'A': 0, 'B': 1, 'X': 2, 'Y': 3, 'LB': 4, 'RB': 5, 'BACK': 6, 'START': 7}
    buttons = [0] * 11
    for name, value in pressed.items():
        buttons[names[name]] = int(value)
    return list(AXES0 if axes is None else axes), buttons


def stick(linear=0., angular=0.):
    axes = list(AXES0)
    axes[1], axes[3] = linear, angular
    return axes


def make(**overrides):
    logic = TeleopLogic(GamepadConfig(**overrides))
    logic.update(*joy(), now=0.)  # every button seen released once
    return logic


def test_shape_deadzone_and_rescale():
    assert shape(0.1, 0.12) == 0.
    assert shape(1.0, 0.12) == 1.
    assert shape(-1.0, 0.12) == -1.
    assert shape(math.nan, 0.12) == 0.
    assert 0 < shape(0.5, 0.12) < 0.5


def test_no_motion_without_deadman_or_fresh_input():
    logic = make()
    logic.update(*joy(stick(1., 1.)), now=1.)
    assert logic.target(1.) == (0., 0.)
    logic.update(*joy(stick(1., 0.), LB=1), now=2.)
    assert logic.target(2.) == (0.10, 0.)
    assert logic.target(2.6) == (0., 0.)  # stale /joy


def test_ackermann_curvature_steering():
    logic = make()
    logic.update(*joy(stick(0., 1.), LB=1), now=1.)
    assert logic.target(1.) == (0., 0.)  # no speed, no turn
    logic.update(*joy(stick(1., 1.), LB=1), now=2.)
    v, w = logic.target(2.)
    assert v == 0.10 and w == pytest.approx(0.10 / 0.4)
    assert abs(w) <= abs(v) / 0.4 + 1e-9
    logic.update(*joy(stick(-1., 1.), LB=1), now=3.)
    v, w = logic.target(3.)
    assert v == -0.10 and w == pytest.approx(-0.10 / 0.4)  # reversing, wheels left
    fast = make(max_linear_mps=0.5, min_turn_radius_m=0.4)
    fast.update(*joy(stick(1., 1.), LB=1), now=1.)
    assert fast.target(1.) == (0.5, 0.5)  # clamped to max_angular_rps


def test_arm_requires_deadman_and_idle_throttle():
    logic = make()
    assert logic.update(*joy(START=1), now=1.) == []
    logic.update(*joy(), now=1.1)
    assert logic.update(*joy(stick(0.8), LB=1, START=1), now=1.2) == []
    logic.update(*joy(LB=1), now=1.3)
    assert logic.update(*joy(stick(0., .145), LB=1, START=1), now=1.4) == ['ARM']
    assert logic.update(*joy(LB=1, START=1), now=1.5) == []  # held, not a new edge


def test_button_held_at_startup_is_ignored():
    logic = TeleopLogic(GamepadConfig())
    assert logic.update(*joy(LB=1, START=1, B=1), now=0.) == []
    assert logic.update(*joy(LB=1, START=1, B=1), now=.1) == []
    logic.update(*joy(LB=1), now=.2)
    assert logic.update(*joy(LB=1, START=1, B=1), now=.3) == ['STOP']


def test_stop_and_estop_win_over_arm():
    logic = make()
    assert logic.update(*joy(LB=1, START=1, BACK=1), now=1.) == ['ESTOP']
    logic.update(*joy(), now=1.1)
    assert logic.update(*joy(LB=1, START=1, B=1, BACK=1), now=1.2) == ['ESTOP', 'STOP']


def test_follow_button_disabled_by_default_and_needs_deadman():
    assert make().update(*joy(LB=1, Y=1), now=1.) == []
    logic = make(follow_button=3)
    assert logic.update(*joy(Y=1), now=1.) == []
    logic.update(*joy(), now=1.1)
    assert logic.update(*joy(LB=1, Y=1), now=1.2) == ['FOLLOW']


def test_follow_and_navigation_hand_back_buttons():
    assert make(follow_button=2).update(*joy(LB=1, Y=1), now=1.) == []  # navigation off by default
    logic = make(follow_button=2, navigation_button=3)
    assert logic.update(*joy(LB=1, X=1), now=1.) == ['FOLLOW']
    logic.update(*joy(LB=1), now=1.1)
    assert logic.update(*joy(LB=1, Y=1), now=1.2) == ['NAVIGATION']
    logic.update(*joy(), now=1.3)
    assert logic.update(*joy(Y=1), now=1.4) == []  # needs the deadman
    with pytest.raises(ValueError):
        GamepadConfig(follow_button=3, navigation_button=3).validate()


def test_malformed_joy_is_invalid():
    logic = make()
    logic.update([0., 0.], [0, 0], now=1.)
    assert not logic.fresh(1.) and logic.target(1.) == (0., 0.)
    axes = stick(1.)
    axes[0] = math.inf
    logic.update(*joy(axes, LB=1), now=2.)
    assert logic.target(2.) == (0., 0.)


def test_slew_limits_growth_but_not_braking():
    assert slew(0., 0.15, 0.4, 0.05) == pytest.approx(0.02)
    assert slew(0.1, 0.0, 0.4, 0.05) == 0.
    assert slew(0.1, 0.05, 0.4, 0.05) == 0.05
    assert slew(0.1, -0.1, 0.4, 0.05) == pytest.approx(-0.02)
    logic = make()
    logic.update(*joy(stick(1.), LB=1), now=1.)
    logic.velocity(1.)
    v1 = logic.velocity(1.05)[0]
    assert 0 < v1 < 0.10
    logic.update(*joy(stick(1.)), now=1.1)  # deadman released
    assert logic.velocity(1.1) == (0., 0.)


@pytest.mark.parametrize('overrides', [
    dict(axis_linear=1, axis_angular=1), dict(deadman_button=7), dict(follow_button=4),
    dict(max_linear_mps=0.8), dict(deadzone=0.6), dict(joy_timeout_s=3.), dict(stop_button=-1),
    dict(max_angular_rps=math.nan), dict(min_turn_radius_m=0.), dict(reset_button=4),
    dict(reset_button=7)])
def test_invalid_config_rejected(overrides):
    with pytest.raises(ValueError):
        GamepadConfig(**overrides).validate()


def test_from_mapping_rejects_unknown_keys():
    with pytest.raises(ValueError):
        GamepadConfig.from_mapping({'axis_lin': 1})


def hold(logic, start, seconds, axes=None, **pressed):
    """Feed /joy at 20 Hz from start for seconds; return the events seen."""
    events, t = [], start
    while t <= start + seconds + 1e-9:
        events += logic.update(*joy(axes, **pressed), now=t)
        t += .05
    return events


def test_reset_disabled_by_default():
    logic = make()
    assert 'RESET' not in hold(logic, 1., 3., LB=1, A=1)


def test_reset_fires_once_per_press_with_deadman_any_stick():
    logic = make(reset_button=0)
    assert hold(logic, 1., .1, LB=1) == []
    assert hold(logic, 1.2, 3., LB=1, A=1) == ['RESET']    # on the press, not after a hold; no repeat
    logic.update(*joy(LB=1), now=4.3)                      # release A
    assert hold(logic, 4.4, .1, axes=stick(angular=.3), LB=1, A=1) == ['RESET']  # drifted stick is fine
    logic.update(*joy(), now=4.6)
    assert hold(logic, 4.7, 1., A=1) == []                 # A alone does nothing


def test_reset_is_dropped_when_a_stop_arrives_together():
    logic = make(reset_button=0)
    logic.update(*joy(LB=1), now=1.)
    assert logic.update(*joy(LB=1, A=1, B=1), now=1.05) == ['STOP']


def test_reset_button_held_at_startup_is_ignored():
    logic = TeleopLogic(GamepadConfig(reset_button=0))
    t, events = 0., []
    while t < 3.:
        events += logic.update(*joy(LB=1, A=1), now=t)
        t += .05
    assert events == []


def dpad(value, linear=0.):
    axes = stick(linear)
    axes[7] = value
    return axes


def test_save_map_disabled_by_default():
    assert hold(make(), 1., 3., axes=dpad(1.), LB=1) == []


@pytest.mark.parametrize('direction', [1., -1.])
def test_save_map_needs_continuous_deadman_hold_with_centered_sticks(direction):
    logic = make(save_map_axis=7)
    assert hold(logic, 1., .9, axes=dpad(direction), LB=1) == []
    assert hold(logic, 1.95, .2, axes=dpad(direction), LB=1) == ['SAVE_MAP']
    assert hold(logic, 2.2, 3., axes=dpad(direction), LB=1) == []  # one per hold
    logic.update(*joy(), now=5.3)
    assert hold(logic, 5.35, 1.1, axes=dpad(direction), LB=1) == ['SAVE_MAP']
    assert hold(logic, 6.5, 2., axes=dpad(direction)) == []  # no deadman
    assert hold(logic, 8.55, 2., axes=dpad(direction, linear=.8), LB=1) == []  # driving


def test_save_map_hold_restarts_after_gap_or_stop_and_ignores_startup_hold():
    logic = make(save_map_axis=7)
    assert hold(logic, 1., .8, axes=dpad(1.), LB=1) == []
    assert hold(logic, 3., .8, axes=dpad(1.), LB=1) == []
    assert logic.update(*joy(dpad(1.), LB=1, B=1), now=3.85) == ['STOP']
    assert hold(logic, 3.9, .9, axes=dpad(1.), LB=1) == []
    held = TeleopLogic(GamepadConfig(save_map_axis=7))
    assert hold(held, 0., 3., axes=dpad(1.), LB=1) == []


def test_save_map_axis_missing_on_pad_keeps_driving():
    logic = make(save_map_axis=9)
    logic.update(*joy(stick(1.), LB=1), now=1.)
    assert logic.target(1.) == (0.10, 0.)
    with pytest.raises(ValueError):
        GamepadConfig(save_map_axis=1).validate()
    with pytest.raises(ValueError):
        GamepadConfig(save_map_hold_s=0.).validate()


@pytest.mark.parametrize('direction,action', [(1., 'RELOCALIZE'), (-1., 'NEW_MAP')])
def test_horizontal_map_gestures(direction, action):
    logic = make(map_action_axis=6, save_map_axis=7, navigation_button=3)
    hat = stick()
    hat[6] = direction
    assert hold(logic, .05, 2., axes=hat, LB=1) == [action]
    assert hold(logic, 2.1, 1.3, axes=hat, LB=1) == []
    logic.update(*joy(), now=3.45)
    assert hold(logic, 3.5, 1.4, axes=hat, LB=1, Y=1) == []
    assert logic.update(*joy(hat, LB=1, B=1), now=4.95) == ['STOP']
    hat[7] = 1.
    assert hold(logic, 5., 1.4, axes=hat, LB=1) == []
    hat[7], hat[1] = 0., .6
    assert hold(logic, 6.45, 1.4, axes=hat, LB=1) == []
    hat[1] = 0.
    assert hold(logic, 10., 1.5, axes=hat, LB=1) == []  # reconnect held
    logic.update(*joy(), now=11.55)
    assert hold(logic, 11.6, 1.2, axes=hat, LB=1) == [action]


def test_navigation_gear_chord_one_per_press_and_stop_precedence():
    logic = make(nav_gears=True, save_map_axis=7, map_action_axis=6)
    assert logic.update(*joy(LB=1, RB=1), now=.05) == ['GEAR']
    assert logic.update(*joy(LB=1, RB=1), now=.10) == []
    for i, (axes, buttons, expected) in enumerate([
            (stick(.5), {}, []), (dpad(1.), {}, []),
            (stick(), {'B': 1}, ['STOP']), (stick(), {'BACK': 1}, ['ESTOP'])]):
        logic.update(*joy(), now=.15+i*.1)
        assert logic.update(*joy(axes, LB=1, RB=1, **buttons), now=.2+i*.1) == expected
    assert make().update(*joy(LB=1, RB=1), now=.05) == []
    assert make(high_gear_enabled=True).update(*joy(LB=1, RB=1), now=.05) == ['GEAR']


def test_manual_gears_and_immediate_neutral():
    logic = make(high_gear_enabled=True)
    for i, (forward, reverse) in enumerate(((.1, .1), (.3, .1), (.5, .3), (.1, .1))):
        t = i * 2.
        for k in range(31):
            now = t + .05 * k
            logic.update(*joy(stick(1.), LB=1), now)
            v, w = logic.velocity(now)
        assert (v, w) == (forward, 0.)
        logic.update(*joy(LB=1), t + 1.55)
        assert logic.velocity(t + 1.55) == (0., 0.)
        logic.update(*joy(stick(-1.), LB=1), t + 1.6)
        assert logic.target(t + 1.6) == (0., 0.)
        for dt in (1.63, 1.67):
            logic.update(*joy(stick(-1.), LB=1), t + dt)
        assert logic.target(t + 1.67) == (-reverse, 0.)
        assert logic.update(*joy(LB=1, RB=1), t + 1.7) == ['GEAR']
        logic.cycle_gear()
        assert logic.update(*joy(LB=1, RB=1), t + 1.8) == []


def test_manual_gear_limits():
    pad = make()
    pad.cycle_gear()
    assert pad.gear == 0
    for limit in (.1, .5, float('nan')):
        with pytest.raises(ValueError):
            make(high_gear_enabled=True, medium_linear_mps=limit)


@pytest.mark.parametrize('before,bounce,rest', [(.875, -.2671, .0624), (-.767, .1471, -.0594)])
@pytest.mark.parametrize('gear', [0, 1, 2])
@pytest.mark.parametrize('cross_neutral', [True, False])
def test_recorded_throttle_rebound(before, bounce, rest, gear, cross_neutral):
    pad = make(high_gear_enabled=True)
    pad.gear = gear
    for t in (.02, .04, .06):
        pad.update(*joy(stick(before, .3), LB=1), t)
        pad.velocity(t)
    assert pad.output[0] * before > 0
    if cross_neutral:
        pad.update(*joy(LB=1), .08)
    pad.update(*joy(stick(bounce, .3), LB=1), .10)
    assert not pad.throttle_idle()
    assert pad.velocity(.10) == pad.velocity(.18) == (0., 0.)
    pad.update(*joy(stick(rest), LB=1), .20)
    assert pad.velocity(.20) == (0., 0.)


def test_reversal_requires_continuous_samples_or_settled_neutral():
    pad = make()
    pad.update(*joy(stick(1.), LB=1), .02)
    for t in (.04, .14, .16, .18):
        pad.update(*joy(stick(-1.), LB=1), t)
        assert pad.target(t) == (0., 0.)
    pad.update(*joy(stick(-1.), LB=1), .21)
    assert pad.target(.21) == (-.1, 0.)
    for t in (.23, .27, .31, .35):
        pad.update(*joy(LB=1), t)
    pad.update(*joy(stick(1.), LB=1), .37)
    assert pad.target(.37) == (.1, 0.)


def test_continuous_input_requires_advancing_stamps_not_throttle_changes():
    from gamepad_teleop.logic import DriveWatchdog
    watch = DriveWatchdog()
    for i in range(1, 101):
        stamp = i * 50_000_000
        assert watch.valid_stamp(stamp, stamp)
    assert not watch.valid_stamp(stamp, stamp)
    assert not watch.valid_stamp(stamp - 1, stamp)


def test_stale_stamps():
    from gamepad_teleop.logic import DriveWatchdog
    watch = DriveWatchdog()
    assert not watch.valid_stamp(0, 1)
    assert watch.valid_stamp(1, 2)
    assert not watch.valid_stamp(1, 2)
    assert not watch.valid_stamp(4, 3)
    assert watch.valid_stamp(5, 200_000_006)
    assert watch.valid_stamp(6, 350_000_006)
    assert not watch.valid_stamp(7, 350_000_008)
