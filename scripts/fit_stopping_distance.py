#!/usr/bin/env python3
"""Every stop in the recorded drives, against the stopping distance the guard reserves. Read-only, offline.

A stop: final /cmd_vel goes to zero and stays zero until the wheels stand. The guard must additionally cover
an old scan, a dead process (the driver keeps the last command) and its own period, so it needs

    v*(scan_timeout + DRIVER_HOLD + 0.05) + rolled(v)  <=  v*reaction + v^2/(2*deceleration)

Wheel odometry cannot see slip. The result is a proposal; it changes no configuration.
"""
import argparse
from pathlib import Path
import sqlite3

import numpy as np

DRIVER_HOLD_S, PERIOD_S = .5, .05


def read(path):
    """[time, forward speed] of the final command and of the wheels. Reads the database itself: a bag cut off
    by a power loss has no metadata.yaml."""
    from rosbags.typesys import Stores, get_typestore
    types, out = get_typestore(Stores.ROS2_HUMBLE), {'/cmd_vel': [], '/odom': []}
    for db in sorted(path.glob('*.db3')) if path.is_dir() else [path]:
        with sqlite3.connect(f'file:{db}?mode=ro', uri=True) as base:
            for topic, kind, stamp, data in base.execute(
                    "select t.name, t.type, m.timestamp, m.data from messages m join topics t on t.id = m.topic_id "
                    "where t.name in ('/cmd_vel', '/odom') order by m.timestamp"):
                m = types.deserialize_cdr(data, kind)
                out[topic].append((stamp*1e-9, (m if topic == '/cmd_vel' else m.twist.twist).linear.x))
    return np.array(out['/cmd_vel']), np.array(out['/odom'])


def stops(wheel, cmd):
    """(time, wheel speed when the command became zero, rolled distance, seconds) per completed stop."""
    out = []
    zero = np.abs(cmd[:, 1]) < 1e-6
    for i in np.flatnonzero(zero[1:] & ~zero[:-1])+1:
        later = np.flatnonzero(~zero[i:])
        end = cmd[i+later[0], 0] if len(later) else cmd[-1, 0]
        t0 = cmd[i, 0]
        before = wheel[(wheel[:, 0] > t0-.15) & (wheel[:, 0] <= t0)]
        roll = wheel[(wheel[:, 0] >= t0) & (wheel[:, 0] <= end)]
        if not len(before) or len(roll) < 3:
            continue
        standing = np.abs(roll[:, 1]) < .01
        # Standing from sample k through the first sample at least 0.2 s later. The wheel data must be gapless up
        # to that sample: a single zero before a gap is no proof, and would make the stop look shorter.
        stop = None
        for k in np.flatnonzero(standing):
            sure = np.searchsorted(roll[:, 0], roll[k, 0]+.2-1e-6)
            if sure < len(roll) and standing[k:sure+1].all():
                stop = k
                break
        if stop is None or np.max(np.diff(roll[:sure+1, 0])) > .15 or roll[0, 0]-t0 > .15:
            continue
        t = np.r_[t0, roll[:stop+1, 0]]
        v = np.abs(np.r_[before[-1, 1], roll[:stop+1, 1]])
        speed = np.max(np.abs(before[:, 1]))
        if speed > .03:
            out.append((t0, float(np.sign(before[-1, 1])*speed), float(np.sum((v[1:]+v[:-1])/2*np.diff(t))), t[-1]-t0))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bags', nargs='+', type=Path)
    ap.add_argument('--reaction', type=float, default=1.35)
    ap.add_argument('--deceleration', type=float, default=.30)
    ap.add_argument('--scan-timeout', type=float, default=.30)
    ap.add_argument('--top', type=float, default=.52, help='speed limit of the guard')
    ap.add_argument('--margin', type=float, default=1.3, help='factor on the measured rolling distance')
    a = ap.parse_args()
    found = []
    for bag in a.bags:
        cmd, wheel = read(bag)
        if len(cmd) < 2 or len(wheel) < 2:
            print(f'{bag}: no commands or no wheel data')
            continue
        new = stops(wheel, cmd)
        found += [(str(bag), *s) for s in new]
        print(f'{bag}: {len(new)} completed stops')
    fixed = a.scan_timeout+DRIVER_HOLD_S+PERIOD_S
    reserve = lambda v, r=a.reaction, d=a.deceleration: v*r+v*v/(2*d)
    print('\n speed  stops  rolled cm: median  max   needed cm   reserved cm')
    for low in np.arange(.05, a.top+.05, .05):
        rolled = [(abs(s[2]), s[3]) for s in found if low <= abs(s[2]) < low+.05]
        if rolled:
            v = low+.05
            worst = max(r for _, r in rolled)
            print(f'{low:.2f}-{v:.2f} {len(rolled):4d} {100*np.median([r for _, r in rolled]):15.1f} {100*worst:6.1f}'
                  f' {100*(v*fixed+a.margin*worst):10.0f} {100*reserve(v):12.0f}')
    if not found:
        return
    v = np.array([abs(s[2]) for s in found])
    need = v*fixed+a.margin*np.array([s[3] for s in found])
    # Below 0.1 m/s the guard's fixed margins around the body dominate; report the shortfall instead of fitting it.
    slow = v < .1
    best = None
    for reaction in np.arange(np.ceil(fixed*20)/20, a.reaction+.301, .05):  # slow stops may need more
        # Largest deceleration that still covers every stop at this reaction time.
        left = (need-v*reaction)[~slow]
        limit = np.min(np.where(left > 0, v[~slow]**2/(2*np.maximum(left, 1e-9)), np.inf))
        deceleration = min(1., np.floor(limit*20)/20)
        if len(left) and deceleration > 0 and (best is None or reserve(a.top, reaction, deceleration) < best[0]):
            best = reserve(a.top, reaction, deceleration), reaction, deceleration
    fast = sum(abs(s[2]) >= .9*a.top for s in found)
    if best:
        print(f'\nproposal: reaction_s {best[1]:.2f}, deceleration_mps2 {best[2]:.2f}: '
              f'{100*best[0]:.0f} cm at {a.top} m/s instead of {100*reserve(a.top):.0f} cm')
        for name, r, d in (('now', a.reaction, a.deceleration), ('proposal', *best[1:])):
            print(f'  below 0.1 m/s {name}: short of the need by up to {100*np.max((need-reserve(v, r, d))[slow], initial=0.):.1f} cm')
    print(f'{fast} stops from at least 90% of {a.top} m/s' + (': too few to change the reserve' if fast < 5 else ''))


if __name__ == '__main__':
    main()
