"""Stop detection on made-up drives with a known rolling distance."""
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from fit_stopping_distance import stops  # noqa: E402


def drive(speed, delay=.2, brake=1., resume=None):
    """Command zero at 2 s; the wheels keep their speed for `delay`, then slow down with `brake`."""
    t = np.arange(0., 6., .05)
    cmd = np.where(t < 2., speed, 0.)
    if resume:
        cmd = np.where(t >= resume, speed, cmd)
    v = np.sign(speed)*np.clip(abs(speed)-brake*np.maximum(t-2.-delay, 0.), 0., abs(speed))
    return np.column_stack([t, v]), np.column_stack([t, cmd])


def test_rolled_distance():
    for speed in (.5, .3, -.2):
        (_, v, rolled, _), = stops(*drive(speed))
        assert v == speed
        assert abs(rolled-(abs(speed)*.2+speed**2/2)) < .015


def test_incomplete_stops_do_not_count():
    assert stops(*drive(.5, resume=2.4)) == []  # driven on before the wheels stood
    wheel, cmd = drive(.5)
    gap = (wheel[:, 0] < 2.1) | (wheel[:, 0] > 2.5)
    assert stops(wheel[gap], cmd) == []  # wheel data missing while rolling


def test_wheel_data_missing_while_confirming_the_stop():
    """The wheels stand from 2.70 s; one zero followed by silence proves nothing."""
    wheel, cmd = drive(.5)
    t = wheel[:, 0]
    assert stops(wheel[(t < 2.72) | (t > 3.1)], cmd) == []  # one zero, then silence for longer than the window
    assert stops(wheel[(t < 2.72) | (t > 2.88)], cmd) == []  # silence inside the window
    assert len(stops(wheel[(t < 2.97) | (t > 3.4)], cmd)) == 1  # already confirmed: a later gap does not matter


def test_false_zero_before_a_gap_does_not_shorten_the_stop():
    wheel, cmd = drive(.5)
    t = wheel[:, 0]
    wheel[np.argmin(np.abs(t-2.3)), 1] = 0.  # still rolling at 0.4 m/s
    assert stops(wheel[(t < 2.32) | (t > 2.55)], cmd) == []
    (_, _, rolled, _), = stops(wheel, cmd)  # no gap: the real stop is found, not the false zero
    assert rolled > .19
