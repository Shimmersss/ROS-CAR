"""Rear-axle Webots model. Never writes the hardware launch tree or the source PROTO."""
import json
from pathlib import Path

# Model origin relative to rear axle, ground to reference frame after settling.
ORIGIN_X, ORIGIN_Z = .069657, .033181 - .0162


def parameters():
    path = Path(__file__).resolve().parents[2] / 'docs/demo/data/20261217/observations.json'
    observations = json.loads(path.read_text())
    g = observations['geometry']
    samples = [e for bag in observations['bags'] for e in bag['stops']
               if e['eligible_forward_mps'] == .10]
    # Equivalent linear ramp for the observed low-speed coast only. No joystick lag.
    decel = min(e['approach_mps'] ** 2 / (2 * e['residual_m']) for e in samples)
    rear = g['rear_overhang_m']
    front = g['length_m'] - rear
    half = g['width_m'] / 2
    # Static simulation allowances for front coast and tracking, steer sweep and reverse.
    x, y, back = round(front + .08, 5), round(half + .055, 5), round(rear + .05, 5)
    return dict(geometry=g, footprint=[[x, y], [x, -y], [-back, -y], [-back, y]],
                coast_decel=decel, turn_radius=.50)


def replace(text, old, new, count=1):
    if text.count(old) != count:
        raise ValueError(f'Unexpected Webots template: {old!r}')
    return text.replace(old, new)


def model_proto(text, profile):
    g = profile['geometry']
    half_track = g['track_m']/2
    front = g['wheelbase_m'] - ORIGIN_X
    # Preserve kingpin spacing, correct wheel centers and collision cylinder widths.
    for sign, old_rear, old_front in [(1, '0.079750', '0.051987'), (-1, '-0.079776', '-0.052013')]:
        text = replace(text, f'-0.069657 {old_rear} 0.016200',
                       f'-0.069657 {sign*half_track:.6f} 0.016200', 2)
        text = replace(text, f'0.073593 {old_front} 0.022000',
                       f'{front:.6f} {sign*.052:.6f} 0.022000', 2)
        text = replace(text, f'0.000000 {sign*.030126:.6f} -0.005800',
                       f'0.000000 {sign*(half_track-.052):.6f} -0.005800', 2)
    text = replace(text, 'height 0.026\n', f"height {g['width_m']-g['track_m']:.6f}\n", 4)
    x, y, z = g['lidar_xyz_from_rear_m']
    text = replace(text, 'translation -0.038 0 0.208',
                   f'translation {x-ORIGIN_X:.6f} {y:.6f} {z-ORIGIN_Z:.6f}')
    text = replace(text, 'translation -0.038000 0.000000 0.000000',
                   f'translation {x-ORIGIN_X:.6f} {y:.6f} {z-ORIGIN_Z-.208:.6f}')
    center = g['length_m']/2 - g['rear_overhang_m'] - ORIGIN_X
    text = replace(text, 'translation 0.014000 0.000000 0.024000',
                   f'translation {center:.6f} 0.000000 0.024000')
    return replace(text, 'size 0.230000 0.154000 0.055000',
                   f"size {g['length_m']:.6f} {g['width_m']:.6f} 0.055000")


def drive(text, profile):
    g = profile['geometry']
    text = replace(text, 'WHEELBASE = .14325', f"WHEELBASE = {g['wheelbase_m']}")
    text = replace(text, 'HALF_TRACK = .159526 / 2', f"HALF_TRACK = {g['track_m']} / 2")
    text = replace(text, 'yaw_limit = abs(v) / .4', f"yaw_limit = abs(v) / {profile['turn_radius']}")
    return replace(text, '    v = max(previous_v - .5 * DT, min(previous_v + .5 * DT, requested_v))',
                   f"""    rate = {profile['coast_decel']} if requested_v == 0 and previous_v > 0 else .5
    v = max(previous_v - rate * DT, min(previous_v + rate * DT, requested_v))""")
