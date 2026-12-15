"""Saved-map navigation cruise limits. A gear never grants motion authority."""
import math

SPEEDS = (.10, .30, .50)
DEFAULT_GEAR = 1  # zero-based
FEEDBACK_MARGIN = .02


def check_profile(safety):
    if not all(safety.get(key) is True for key in (
            'geometry_confirmed', 'mount_calibrated', 'stopping_model_confirmed')):
        raise ValueError('Navigation gears require confirmed vehicle geometry, mount and stopping model')
    if not float(safety['max_linear_mps']) >= SPEEDS[-1]+FEEDBACK_MARGIN:
        raise ValueError('Navigation gears require 0.50 m/s plus wheel feedback headroom')


def scale(v, w, cap, angular_cap):
    """Limit both components together. Never speed up a turn or approach command."""
    if not all(math.isfinite(value) for value in (v, w)):
        raise ValueError('nonfinite navigation command')
    ratio = max(1., abs(v)/cap, abs(w)/angular_cap)
    return v/ratio, w/ratio


def requested_gear(request, epoch, now_ns, previous_ns, current):
    if not isinstance(request, dict) or type(epoch) is not int or epoch < 0:
        return None
    t = request.get('stamp_ns')
    if (type(request.get('epoch')) is not int or request['epoch'] != epoch
            or type(t) is not int or t <= 0 or t <= previous_ns or not 0 <= now_ns-t <= 300_000_000):
        return None
    return (current+1) % len(SPEEDS)
