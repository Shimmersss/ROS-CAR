"""Export the three recorded benchmark runs for offline, read-only inspection."""
import json
from pathlib import Path
import re

import yaml
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'artifacts/webots-roscar'
RUNS = [('20261218-003220-0vTP5f', '横穿让行', 'crossing'),
        ('20261218-003331-hjpFA7', '绕过四腿椅', 'chair'),
        ('20261218-002843-g3dkJT', '原方案 · 横穿接触', 'crossing')]


def walls(source=SOURCE):
    cfg = yaml.safe_load((source / 'map.yaml').read_text())
    x, y, _ = cfg['origin']
    r = cfg['resolution']
    with Image.open(source / cfg['image']) as im:
        for i in range(im.width):
            for j in range(im.height):
                u, v = x + i*r, y + (im.height-1-j)*r
                if -1 < u < 4.1 and -1.6 < v < 1.6 and im.getpixel((i, j)) < 255*(1-cfg['occupied_thresh']):
                    yield [round(u, 3), round(v, 3), r]


def export(name, label, scene):
    folder = SOURCE / name
    goal = json.loads((folder / 'goal-01.json').read_text())
    start = float(re.search(r'started at sim time ([\d.]+)', (folder / 'webots.log').read_text())[1])
    events = [[round(float(t)-start, 3), reason] for t, reason in re.findall(
        r'Yield t=([\d.]+) (.+)', (folder / 'webots-bridge.log').read_text())
        if float(t)-start <= goal['nav_time_s']]
    rows = [[round(p[k], 4) for k in ('t', 'x', 'y', 'yaw', 'speed', 'v', 'wall_contacts')]
            for p in goal['trace'] if p['t'] <= goal['nav_time_s'] + 1e-6]
    return dict(name=name, label=label, scene=scene, rows=rows, events=events,
                goal=goal['goal'], error=goal['error_m'], length=goal['path_length_m'],
                contacts=goal['wall_contact_samples'])


if __name__ == '__main__':
    data = dict(walls=list(walls()), runs=[export(*args) for args in RUNS])
    output = ROOT / 'scripts/nav_console/replay-data.js'
    output.write_text('window.REPLAY = ' + json.dumps(data, ensure_ascii=False, allow_nan=False,
                                                     separators=(',', ':')) + ';\n')
