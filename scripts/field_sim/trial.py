"""Repeat a situation from the car's run of 2026-12-23 in the running field and report what happened."""
import json
import math
import os
from pathlib import Path
import sys
import time
from urllib.request import Request, urlopen

BASE = 'http://127.0.0.1:'+os.environ.get('FIELD_PORT', '8790')
DEG = math.pi/180
TRIALS = {  # start pose, goal, people standing from the start, seconds
    'straight': ((0., -.3, 0.), (3., -.3), [], 45),
    'long': ((-9., -.4, 0.), (4., -.5), [], 100),
    'turnaround': ((-10.06, -.54, 163*DEG), (-5.5, -.3), [], 90),
    'wall': ((-7.6, -1.21, -154*DEG), (-10.09, -.51), [], 60),
    'squeeze': ((-6.3, -.75, 170*DEG), (-10.09, -.51), [(-7.6, -.5)], 60),
    'corner': ((-9., -.4, 0.), (-4.9, -4.6), [], 90),  # 90 degrees right into the side corridor
    # Routes a user picked on the page on 2026-12-24.
    'between': ((-9., -.4, 0.), (0., -.1), [(-5.86, -.06), (-6.39, -.76)], 90),
    'room': ((3.84, .99, 2.33), (4.22, 2.97), [], 90),
    'aisle': ((4.86, -.36, 0.), (2.13, 3.32), [], 120),
    'person': ((-6.5, -.4, 0.), (-1.5, -.4), [(-4., -.4)], 60),
    # Starts of the first 0.50 m/s drive, 2026-12-24. At 'rock' something unmapped stood 4 cm behind the car.
    'rock': ((-.28, -.10, -76*DEG), (-8.88, -.5), [(-.13, .52)], 90),
    'uturn': ((12.33, .47, 10*DEG), (-4.8, -3.79), [], 120),
    'side': ((-4.73, -4.28, -65*DEG), (8.25, -.12), [], 120),
    # Someone steps in 1.1 m ahead of the moving car and stays.
    'stepin': ((-9., -.4, 0.), (-4., -.4), [], 80),
    # Two people with a 1 m gap between them, gone after 12 s.
    'gap': ((-9., -.4, 0.), (-4., -.4), [], 80),
    # Four people across the 2.55 m corridor, 0.24 m apart: no way through until they leave after 12 s.
    'closed': ((-9., -.4, 0.), (-4., -.4), [], 80),
}

STEPS = {'stepin': (-.35,), 'gap': (-.9, .1), 'closed': (-1.0, -.42, .15, .73)}  # y of the people who appear


def state():
    return json.loads(urlopen(BASE+'/state', timeout=3).read())


def ask(**item):
    urlopen(Request(BASE+'/ask', json.dumps(item).encode()), timeout=3).read()


def wait(ready, seconds, what):
    end = time.monotonic()+seconds
    while not ready(state()):
        if time.monotonic() > end:
            raise SystemExit(f'{what}: {json.dumps({k: v for k, v in state().items() if k not in ("map", "trail", "plan")})}')
        time.sleep(.1)


def run(name):
    start, goal, people, limit = TRIALS[name]
    wait(lambda s: s.get('pose') and s['mode'][1] in ('IDLE', 'ACTIVE'), 60, 'navigation not ready')
    ask(do='stop')
    wait(lambda s: s['mode'][1] == 'IDLE' and abs(s['v']) < .01, 10, 'did not stop')
    ask(do='clear')
    ask(do='place', x=start[0], y=start[1], yaw=start[2])
    for i, (x, y) in enumerate(people):
        ask(do='person', x=x, y=y, n=i)
    time.sleep(4)  # let the costmaps see the new surroundings
    ask(do='arm')
    wait(lambda s: s['mode'][1] == 'ACTIVE', 12, 'not authorized')
    time.sleep(1)  # the navigator learns of the authorization from the next state messages
    ask(do='goal', x=goal[0], y=goal[1], yaw=math.atan2(goal[1]-start[1], goal[0]-start[0]))
    begin, reasons, driven, reverse, last, turned, before = time.monotonic(), {}, 0., 0., state(), None, 0.
    shown, moved_at, anchor = None, 0., start
    stopped, held, gear, changes, stepped, top = 0., 0., 0, 0, None, [0., 0.]
    left, resumed, bends = None, None, []
    while time.monotonic()-begin < limit:
        time.sleep(.1)
        s, now = state(), time.monotonic()-begin
        step = math.dist(s['pose'][:2], last['pose'][:2])
        driven, reverse = driven+step, reverse+(step if s['v'] < -.01 else 0.)
        dt, before = now-before, now
        if abs(s['v']) > .02 and abs(s['w']/s['v']) > .5:
            bends.append(abs(s['v']))
        stopped += dt if abs(s['v']) < .02 else 0.
        held += dt if s['guard'][1] in ('requested_direction_blocked', 'obstacle_in_stopping_envelope') else 0.
        top = [max(top[0], s['v']), min(top[1], s['v'])]
        if abs(s['v']) > .03 and gear != (gear := 1 if s['v'] > 0 else -1):
            changes += 1
        if stepped is None and name in STEPS and s['pose'][0] > -7.8:
            stepped = now
            x = s['pose'][0]+1.1
            for i, y in enumerate(STEPS[name]):
                ask(do='person', x=x, y=y, n=i)
        if name in ('gap', 'closed') and stepped and now-stepped > 12.:
            ask(do='clear')
            print('%5.1f s people leave, car at (%.2f, %.2f)' % (now, *s['pose'][:2]), flush=True)
            stepped, left = math.inf, now
        if left and resumed is None and s['v'] > .05:
            resumed = round(now-left, 1)
        reasons[s['reason']] = round(reasons.get(s['reason'], 0.)+.1, 1)
        if math.dist(anchor[:2], s['pose'][:2]) > .03:
            anchor, moved_at = s['pose'], now
        if s['reason'] != shown and now-moved_at < 3.:
            shown = s['reason']
            print('%5.1f s (%.2f, %.2f, %.0f) %s' % (now, *s['pose'][:2], math.degrees(s['pose'][2]), shown), flush=True)
        heading = math.atan2(math.sin(s['pose'][2]), math.cos(s['pose'][2]))
        if turned is None and name == 'turnaround' and abs(heading) < .26 and s['v'] > .1:
            turned = round(now, 1)
        last = s
        if s['reason'] == 'goal_reached' and now > 1. or now-moved_at > 30.:
            break
    result = dict(
        trial=name, reached=last['reason'] == 'goal_reached', seconds=round(now, 1),
        facing_goal_after=turned, moving_after_clear_s=resumed,
        mean_in_turns=round(sum(bends)/max(len(bends), 1), 2), end=[round(v, 2) for v in last['pose'][:2]],
        driven_m=round(driven, 2), reversed_m=round(reverse, 2), gear_changes=max(changes-1, 0),
        stopped_s=round(stopped, 1), guard_held_s=round(held, 1), top=[round(t, 2) for t in top],
        contacts=last['contacts'], rate=last['rate'], seconds_in=reasons)
    return result


if __name__ == '__main__':
    if sys.argv[1:] == ['--smoke']:
        output = Path(os.environ['FIELD_SMOKE_RESULT'])
        result = run('straight')
        wait(lambda s: abs(s['v']) < .01, 5, 'did not settle')
        final = state()
        error = math.dist(TRIALS['straight'][1], final['pose'][:2])
        if not result['reached'] or final['contacts'] or error > .10:
            raise SystemExit(f'Straight trial failed: {error:.3f} m from goal, {final["contacts"]} contacts')
        result.update(error_m=round(error, 4), end=[round(v, 3) for v in final['pose'][:2]])
        output.write_text(json.dumps(result, ensure_ascii=False)+'\n')
    else:
        for trial in sys.argv[1:] or ['straight']:
            print(json.dumps(run(trial), ensure_ascii=False), flush=True)
