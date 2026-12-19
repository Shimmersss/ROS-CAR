"""Score actual Webots traces. Ground truth is never sent to Nav2."""
import json
import math
from pathlib import Path
import sys

from moving_box import MOTIONS, lateral


def clearance(p, geometry, scene='crossing'):
    # Distance from the static chassis rectangle to the moving square in 'crossing'.
    # Separating-axis test followed by vertex-to-rectangle distances in both frames.
    c, s = math.cos(p['yaw']), math.sin(p['yaw'])
    a, b = geometry['length_m']/2, geometry['width_m']/2
    offset = a - geometry['rear_overhang_m']
    dx = 1.55 - p['x'] - offset*c
    dy = lateral(p['t'], scene) - p['y'] - offset*s
    u, v = c*dx + s*dy, -s*dx + c*dy
    h = .16
    if (abs(dx) <= h + abs(c)*a + abs(s)*b and abs(dy) <= h + abs(s)*a + abs(c)*b
            and abs(u) <= a + h*(abs(c)+abs(s)) and abs(v) <= b + h*(abs(c)+abs(s))):
        return 0.

    def point(x, y, w, z):
        return math.hypot(max(0., abs(x)-w), max(0., abs(y)-z))

    return min(min(point(dx-i*a*c+j*b*s, dy-i*a*s-j*b*c, h, h),
                   point(u+h*(i*c+j*s), v+h*(-i*s+j*c), a, b))
               for i in (-1, 1) for j in (-1, 1))


def cusps(plan):
    """Count >90 degree direction flips between consecutive nonzero segments."""
    steps = [(u-x, v-y) for (x, y), (u, v) in zip(plan, plan[1:])
             if math.hypot(u-x, v-y) > 1e-4]
    return sum(dx*du + dy*dv < 0 for (dx, dy), (du, dv) in zip(steps, steps[1:]))


def transients(path):
    # Same sampling window for previous and current recordings. Include valid
    # safety stops and the terminal slowdown, but don't count reverse as speed loss.
    peak_drop = step = 0.
    begin = 0
    for i, q in enumerate(path):
        while q['t'] - path[begin]['t'] > .5:
            begin += 1
        peak_drop = max(peak_drop, max(p['speed'] for p in path[begin:i+1]) - max(q['speed'], 0.))
        if i:
            step = max(step, path[i-1]['v']-max(q['v'], 0.))
    return dict(max_speed_drop_500ms=peak_drop, max_command_drop=step)


def score(folder):
    r = json.loads((folder/'goal-01.json').read_text())
    path = r.pop('trace')
    controller, scene = (folder/'trial.txt').read_text().split()
    log = (folder/'webots-nav2.log').read_text()
    bridge = (folder/'webots-bridge.log').read_text()
    active = [p for p in path if abs(p['speed']) > .01]
    if not active:
        raise ValueError('No vehicle movement')
    segments = [(p, q['t']-p['t']) for p, q in zip(path, path[1:])
                if active[0]['t'] <= p['t'] < active[-1]['t']]
    result = dict(controller=controller, scene=scene, status=r['status'], time_s=r['nav_time_s'],
                  max_lateral_m=max(abs(p['y']) for p in path),
                  path_m=r['path_length_m'], error_m=r['error_m'], contacts=r['wall_contact_samples'],
                  final_speed=r['final_second_max_speed_mps'], coast_m=r['coast_m'],
                  stationary_s=sum(dt for p, dt in segments if abs(p['speed']) <= .01),
                  max_reverse_cmd_mps=max(0., -min(p['v'] for p in path)),
                  max_reverse_speed_mps=max(0., -min(p['speed'] for p in path)),
                  reverse_m=sum(-dt*p['speed'] for p, dt in segments if p['speed'] < -.01),
                  crossing_events=bridge.count(' crossing\n'),
                  planner_aborts=log.count('[compute_path_to_pose] [ActionServer] Aborting handle'),
                  controller_aborts=log.count('[follow_path] [ActionServer] Aborting handle'),
                  new_paths=log.count('Passing new path to controller'))
    result.update(transients(path))
    display = folder/'display.jsonl'
    if display.exists():
        # Compare the initial route with later global plans, independently of
        # the true axle trace and the MPPI optimizer's selected trajectory.
        initial = peak = None
        samples = flips = 0
        targets = []
        reverse_start = resumed = None
        # Group contiguous display samples by active constraint. Do not
        # attribute a stop or a constraint transition to open-road motion.
        drops, window, previous_reason = {}, [], None
        gaps = 0
        stale = False
        previous = None
        with display.open() as stream:
            for line in stream:
                frame = json.loads(line)
                if frame['plan'] and frame['plan'] != previous:
                    previous = frame['plan']
                    flips = max(flips, cusps(previous))
                    offset = max(abs(y) for x, y in frame['plan'])
                    if initial is None:
                        initial = peak = offset
                    peak = max(peak, offset)
                samples += bool(frame['optimal'])
                reason = frame.get('veto') or frame.get('reason')
                if reason != previous_reason or frame['state'] != -1:
                    window.clear()
                previous_reason = reason
                if frame['state'] == -1:
                    if reason:
                        window = [(t, v) for t, v in window if frame['time'] - t <= .5]
                        window.append((frame['time'], max(0., frame['speed'])))
                        drop = max(v for _, v in window) - window[-1][1]
                        drops[reason] = max(drops.get(reason, 0.), round(drop, 5))
                    gap = frame['veto'] == 'scan unavailable'
                    gaps += int(gap and not stale)
                    stale = gap
                    if reverse_start is None and frame['cmd'] < -.001 and frame['speed'] <= .01:
                        reverse_start = frame['time']
                    if reverse_start is not None and resumed is None and frame['speed'] > .05 and frame['cmd'] > .05:
                        resumed = frame['time']
                if frame.get('profile') and frame.get('cap') is not None:
                    targets.append(frame['cap'])
        result['display_drop_500ms_by_reason'] = drops
        result['scan_gaps'] = gaps
        if reverse_start is not None and resumed is not None:
            result['reverse_to_forward_s'] = resumed-reverse_start
        result.update(initial_plan_lateral_m=initial, max_plan_lateral_m=peak,
                      prediction_frames=samples, max_plan_cusps=flips)
        if targets:
            result.update(cruise_min_mps=min(targets), cruise_max_mps=max(targets),
                          unique_references=len(set(targets)),
                          max_command_mps=max(p['v'] for p in path),
                          peak_speed_mps=max(p['speed'] for p in path))
    if (folder/'vehicle.json').exists():
        result['planning'] = (folder/'planning.txt').read_text().strip()
        if scene in MOTIONS:
            g = json.loads((folder/'vehicle.json').read_text())['geometry']
            result['crossing_clearance_m'] = min(clearance(p, g, scene) for p in path)
    return {k: round(v, 5) if isinstance(v, float) else v for k, v in result.items()}


if __name__ == '__main__':
    for name in sys.argv[1:]:
        print(json.dumps(score(Path(name))))
