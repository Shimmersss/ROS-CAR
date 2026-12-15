"""Rebuild the local Webots scene from the edited ROS occupancy grid."""
from pathlib import Path
import shutil
import sys

import numpy as np
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parents[2]
MODEL = ROOT / 'artifacts/webots-indoor-refined-20261208'
OUT = ROOT / 'artifacts/webots-roscar'
MAP = ROOT / 'data/maps/map_20261211_181052_final.yaml'
sys.path.insert(0, str(MODEL))
from reconstruct_measured_scene import rectangles
from cloud_to_navmap import binary_cloud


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


def build():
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
EXTERNPROTO "../protos/MiniAkmMid360.proto"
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
    for i, ((left, right, _), bottom, top) in enumerate(rectangles(wall)):
        covered[bottom:top, left:right] += 1
        px, py = ox+(left+right)*r/2, oy+(bottom+top)*r/2
        world.append(f'''Solid {{ locked TRUE name "wall {i}" translation {px:.6f} {py:.6f} {height/2}
  children [ Shape {{ appearance PBRAppearance {{ baseColor .25 .36 .44 roughness 1 metalness 0 }}
    geometry DEF WALL_{i} Box {{ size {(right-left)*r:.6f} {(top-bottom)*r:.6f} {height} }} }} ]
  boundingObject USE WALL_{i}
}}''')
    np.testing.assert_array_equal(covered, wall)
    template = (MODEL/'worlds/kth_measured_drive.wbt').read_text()
    world.append('''DEF BENCHMARK_CAR MiniAkmMid360 {
  translation .069657 0 .0173
  name "ROSCAR mini_akm"
  controller "benchmark"
  supervisor TRUE
}''')
    world.append(template[template.index('DEF CAR_INDICATOR Pose'):])
    (OUT/'worlds').mkdir(parents=True, exist_ok=True)
    (OUT/'worlds/roscar.wbt').write_text('\n'.join(world))
    if not (OUT/'protos').exists():
        (OUT/'protos').symlink_to(MODEL/'protos', target_is_directory=True)
    controller = OUT/'controllers/benchmark'
    shutil.copytree(MODEL/'controllers/benchmark', controller, dirs_exist_ok=True,
                    ignore=shutil.ignore_patterns('__pycache__', 'runtime.ini'))
    (controller/'runtime.ini').write_text(f'[python]\nCOMMAND = {sys.executable}\n')
    ui = controller/'minimap.py'
    ui.write_text(ui.read_text().replace('精细车间 · Webots', 'ROSCAR · 走廊仿真'))
    html = controller/'minimap.html'
    html.write_text(html.read_text().replace('560px', '1180px').replace('640 / Math.max', '1456 / Math.max'))
    shutil.copy2(MAP, OUT/'map.yaml')
    shutil.copy2(pgm, OUT/pgm.name)
    cloud = surfaces(wall, free, r, cfg['origin'], height)
    binary_cloud(OUT/'scene.pcd', cloud)
    print(f'{cols}x{rows}, {wall.sum()} occupied cells, {len(world)-3} boxes, {len(cloud)} reference points')


if __name__ == '__main__':
    build()
