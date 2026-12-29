"""Render the existing simulation adapter inside the disposable Humble container."""
import json
import math
from pathlib import Path

from vehicle import replace


def render(script, profile, tuned, simple_turns=False):
    point = profile['geometry']['lidar_xyz_from_rear_m']
    fp = profile['footprint']
    script = replace(script, 'xyz=[.031657,0.,.224981]', f'xyz={point}')
    script = replace(script, '[[.32,.15],[.32,-.15],[-.08,-.15],[-.08,.15]]', str(fp))
    if tuned:
        # The upstream launcher computes inflation from the old symmetric guard box.
        # Bound it to the padded polygon's circumscribed radius plus 15 cm instead.
        inflation = round(max(math.hypot(*p) for p in fp) + .15, 4)
        script = replace(script, 'path.write_text(text)', f'''text = text.replace("c['inflation_layer']['inflation_radius']=radius+.15",
                    "c['inflation_layer']['inflation_radius']={inflation}")
assert "c['inflation_layer']['inflation_radius']={inflation}" in text
path.write_text(text)''')
        script = replace(script, 'controller[\'failure_tolerance\'] = .7',
                         "controller['failure_tolerance'] = 1.5")
    if simple_turns:
        script = replace(script, 'change_penalty=.15, cost_penalty=3.0',
                         'change_penalty=2.0, cost_penalty=3.0')
    return script


if __name__ == '__main__':
    import os
    profile = json.loads(Path('/scene/vehicle.json').read_text())
    tuned = os.environ['WEBOTS_PLANNING'] == 'adaptive'
    target = Path('/tmp/roscar-nav.sh')
    target.write_text(render(Path('/sim/run_nav2.sh').read_text(), profile, tuned,
                             os.environ.get('WEBOTS_SIMPLE_TURNS') == '1'))
