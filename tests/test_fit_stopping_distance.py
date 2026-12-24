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
