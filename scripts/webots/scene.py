"""Rebuild the local Webots scene from the edited ROS occupancy grid."""
from pathlib import Path
import json
import os
import vehicle
from moving_box import MOTIONS
import shutil
import sys

import numpy as np
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parents[2]
SIM = ROOT / 'simulation/webots'
OUT = ROOT / 'artifacts/webots-roscar'
MAP = ROOT / 'simulation/maps/legacy/map_20261211_181052_final.yaml'
sys.path.insert(0, str(ROOT / 'simulation'))
from geometry import rectangles  # noqa: E402
import prepare_vehicle  # noqa: E402


def binary_cloud(filename, xyz):
    count = len(xyz)
    header = (f'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n'
              f'COUNT 1 1 1\nWIDTH {count}\nHEIGHT 1\nPOINTS {count}\nDATA binary\n')
    filename.write_bytes(header.encode() + np.ascontiguousarray(xyz, dtype='<f4').tobytes())


def surfaces(wall, free, resolution, origin, height):
    """Sample exposed vertical faces only, never the internal box seams."""
    y, x = np.nonzero(free)
    pieces = [np.column_stack(((x+.5)*resolution, (y+.5)*resolution, np.zeros(len(x))))]
    z = np.arange(resolution/2, height, resolution)
    padded = np.pad(free, 1)
    rows, cols = wall.shape
    for dx, dy in ((0, 1), (0, -1), (1, 0), (-1, 0)):
        adjacent = padded[1+dy:1+dy+rows, 1+dx:1+dx+cols]
        y, x = np.nonzero(wall & adjacent)
        pieces.append(np.column_stack((np.repeat((x+.5+.5*dx)*resolution, len(z)),
                                       np.repeat((y+.5+.5*dy)*resolution, len(z)),
                                       np.tile(z, len(x)))))
    return np.vstack(pieces) + origin


def build(out=OUT, model_dir=None):
    cfg = yaml.safe_load(MAP.read_text())
    ox, oy, yaw = cfg['origin']
    r = cfg['resolution']
    if yaw or cfg['negate'] or cfg['mode'] != 'trinary' or r <= 0:
        raise ValueError('Expected a non-inverted axis-aligned trinary map')
    pgm = MAP.with_name(cfg['image'])
    with Image.open(pgm) as image:
        p = 1 - np.flipud(np.asarray(image.convert('L'))) / 255.
    wall, free = p > cfg['occupied_thresh'], p < cfg['free_thresh']
    rows, cols = wall.shape
    y, x = np.indices(p.shape)
    if not np.all(free[np.hypot(ox+(x+.5)*r, oy+(y+.5)*r) <= .35]):
        raise ValueError('Origin is obstructed')
    height = 2.4  # Assumed wall height, independent of the original unedited scan.
    cx, cy = ox+cols*r/2, oy+rows*r/2
    world = [f'''#VRML_SIM R2025a utf8
EXTERNPROTO "../measured/MiniAkmMid360.proto"
WorldInfo {{ basicTimeStep 8 coordinateSystem "ENU"
  contactProperties [ ContactProperties {{ material1 "floor" material2 "default" coulombFriction [ 0.9 ] }} ]
}}
DEF FOLLOW_VIEW Viewpoint {{ orientation -0.577350269 0.577350269 0.577350269 2.094395102
  position {cx} {cy} {max(rows,cols)*r*.9} fieldOfView 1.1 }}
Background {{ skyColor [ .74 .80 .85 ] }}
DirectionalLight {{ ambientIntensity .64 intensity .8 direction -.4 -.5 -1 }}
Solid {{ locked TRUE name "floor" contactMaterial "floor" translation {cx} {cy} -.025
  children [ Shape {{ appearance PBRAppearance {{ baseColor .78 .80 .78 roughness 1 metalness 0 }}
    geometry DEF FLOOR Box {{ size {cols*r} {rows*r} .05 }} }} ]
  boundingObject USE FLOOR
}}''']
    covered = np.zeros_like(wall, dtype=int)
    for i, (left, right, bottom, top, _) in enumerate(rectangles(wall)):
        covered[bottom:top, left:right] += 1
        px, py = ox+(left+right)*r/2, oy+(bottom+top)*r/2
        world.append(f'''Solid {{ locked TRUE name "wall {i}" translation {px:.6f} {py:.6f} {height/2}
  children [ Shape {{ appearance PBRAppearance {{ baseColor .25 .36 .44 roughness 1 metalness 0 }}
    geometry DEF WALL_{i} Box {{ size {(right-left)*r:.6f} {(top-bottom)*r:.6f} {height} }} }} ]
  boundingObject USE WALL_{i}
}}''')
    np.testing.assert_array_equal(covered, wall)
    # Physical obstacles only. Keep them out of both reference maps.
    scenario = os.getenv('WEBOTS_SCENARIO', 'empty')
    boxes = {
        'empty': [],
        **{k: [(1.55, -.91, .32, .32, 1.55)] for k in MOTIONS},
        'chair': [(x, y, .045, .045, .45) for x in (1.45, 1.83) for y in (0., .38)]
                 + [(1.64, .19, .43, .43, .04)],
        'corner': [(1.65, .30, .50, .62, 1.)],
        'narrow': [(1.7, y, 1., .35, .75) for y in (-.50, .50)],
    }[scenario]
    for i, (x, y, dx, dy, dz) in enumerate(boxes):
        z = .47 if scenario == 'chair' and i == 4 else dz/2
        world.append(f"""DEF BOX_{i} Solid {{ locked TRUE name "test obstacle {i}" translation {x} {y} {z}
  children [ Shape {{ appearance PBRAppearance {{ baseColor .94 .45 .12 roughness 1 metalness 0 }}
    geometry DEF TEST_{i} Box {{ size {dx} {dy} {dz} }} }} ]
  boundingObject USE TEST_{i}
}}""")
    world.append('''DEF BENCHMARK_CAR MiniAkmMid360 {
  translation .069657 0 .0173
  name "ROSCAR mini_akm"
  controller "benchmark"
  supervisor TRUE
}''')
    for name, position, color, radius in (
            ('CAR_INDICATOR', '0 0 .009', '.02 .69 .94', .22),
            ('PICK_CURSOR', '-20 -20 .012', '.92 .66 .02', .18),
            ('SELECTED_GOAL', '-20 -20 .013', '1 .32 .025', .19)):
        world.append(f"""DEF {name} Pose {{
  translation {position}
  children [ Shape {{ appearance PBRAppearance {{ baseColor {color} roughness 1 metalness 0 }}
    geometry Cylinder {{ radius {radius} height .003 }} }} ]
}}""")
    (out/'worlds').mkdir(parents=True, exist_ok=True)
    profile = vehicle.parameters()
    (out/'vehicle.json').write_text(json.dumps(profile, indent=2))
    generated = out/'measured'
    generated.mkdir(exist_ok=True)
    proto = 'MiniAkmMid360.proto'
    if model_dir is None:
        model_dir = prepare_vehicle.prepare()
    model = vehicle.model_proto((model_dir/proto).read_text(), profile)
    if os.getenv('WEBOTS_SPEED') == 'dynamic':
        # 0.50 m/s with 33.181 mm tires needs >15 rad/s even before turning.
        model = vehicle.replace(model, 'maxVelocity 15.0', 'maxVelocity 18.0', 4)
    (generated/proto).write_text(model)
    prepare_vehicle.link_meshes(generated/'meshes', model_dir)
    (out/'worlds/roscar.wbt').write_text('\n'.join(world))
    controller = out/'controllers/benchmark'
    shutil.copytree(SIM/'benchmark', controller, dirs_exist_ok=True,
                    ignore=shutil.ignore_patterns('__pycache__', 'runtime.ini'))
    shutil.copy2(ROOT/'scripts/webots/moving_box.py', controller/'moving_box.py')
    (controller/'runtime.ini').write_text(f'[python]\nCOMMAND = {sys.executable}\n')
    (controller/'scene.json').write_text(json.dumps(dict(scenario=scenario, boxes=boxes)))
    shutil.copy2(MAP, out/'map.yaml')
    shutil.copy2(pgm, out/pgm.name)
    from archive_live import page
    (controller/'live.html').write_text(page(source=out))
    cloud = surfaces(wall, free, r, cfg['origin'], height)
    binary_cloud(out/'scene.pcd', cloud)
    print(f'{cols}x{rows}, {wall.sum()} occupied cells, {len(boxes)} obstacles, {len(cloud)} reference points')


if __name__ == '__main__':
    build()
