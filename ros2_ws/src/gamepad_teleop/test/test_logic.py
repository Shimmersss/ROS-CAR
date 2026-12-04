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
    assert logic.target(2.) == (0.15, 0.)
    assert logic.target(2.6) == (0., 0.)  # stale /joy


def test_ackermann_curvature_steering():
    logic = make()
    logic.update(*joy(stick(0., 1.), LB=1), now=1.)
    assert logic.target(1.) == (0., 0.)  # no speed, no turn
    logic.update(*joy(stick(1., 1.), LB=1), now=2.)
    v, w = logic.target(2.)
    assert v == 0.15 and w == pytest.approx(0.15 / 0.4)
    assert abs(w) <= abs(v) / 0.4 + 1e-9
    logic.update(*joy(stick(-1., 1.), LB=1), now=3.)
    v, w = logic.target(3.)
    assert v == -0.10 and w == pytest.approx(-0.10 / 0.4)  # reversing, wheels left
    fast = make(max_linear_mps=0.5, min_turn_radius_m=0.4)
    fast.update(*joy(stick(1., 1.), LB=1), now=1.)
    assert fast.target(1.) == (0.5, 0.5)  # clamped to max_angular_rps


def test_arm_requires_deadman_and_centered_sticks():
    logic = make()
    assert logic.update(*joy(START=1), now=1.) == []
    logic.update(*joy(), now=1.1)
    assert logic.update(*joy(stick(0.8), LB=1, START=1), now=1.2) == []
    logic.update(*joy(LB=1), now=1.3)
    assert logic.update(*joy(LB=1, START=1), now=1.4) == ['ARM']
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
    assert 0 < v1 < 0.15
    logic.update(*joy(stick(1.)), now=1.1)  # deadman released
    assert logic.velocity(1.1) == (0., 0.)


@pytest.mark.parametrize('overrides', [
    dict(axis_linear=1, axis_angular=1), dict(deadman_button=7), dict(follow_button=4),
    dict(max_linear_mps=0.8), dict(deadzone=0.6), dict(joy_timeout_s=3.), dict(stop_button=-1),
    dict(max_angular_rps=math.nan), dict(min_turn_radius_m=0.), dict(reset_button=4),
    dict(reset_button=7), dict(reset_hold_s=.5), dict(reset_hold_s=math.inf)])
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


def test_reset_needs_continuous_deadman_hold_with_centered_sticks():
    logic = make(reset_button=0)
    assert hold(logic, 1., 1.9, LB=1, A=1) == []           # not yet 2 s
    assert hold(logic, 2.95, .2, LB=1, A=1) == ['RESET']  # crosses 2 s once
    assert hold(logic, 3.2, 3., LB=1, A=1) == []           # held on: no repeat
    logic.update(*joy(), now=6.3)                          # release
    assert hold(logic, 6.4, 2.1, LB=1, A=1) == ['RESET']  # a new hold resets again
    assert hold(logic, 9., 3., A=1) == []                  # A alone does nothing
    assert hold(logic, 12.1, 3., axes=stick(linear=.8), LB=1, A=1) == []  # sticks must be centered


def test_reset_hold_restarts_after_joy_gap_or_stop():
    logic = make(reset_button=0)
    assert hold(logic, 1., 1.5, LB=1, A=1) == []
    # /joy silent for 1 s, then the hold resumes: the clock restarts.
    assert hold(logic, 3.5, 1.5, LB=1, A=1) == []
    assert hold(logic, 5.05, .5, LB=1, A=1) == ['RESET']
    logic.update(*joy(), now=6.)
    assert hold(logic, 6.1, 1.5, LB=1, A=1) == []
    assert logic.update(*joy(LB=1, A=1, B=1), now=7.65) == ['STOP']  # a stop restarts the hold
    assert hold(logic, 7.7, 1.9, LB=1, A=1, B=1) == []


def test_reset_button_held_at_startup_is_ignored():
    logic = TeleopLogic(GamepadConfig(reset_button=0))
    t, events = 0., []
    while t < 3.:
        events += logic.update(*joy(LB=1, A=1), now=t)
        t += .05
    assert events == []
