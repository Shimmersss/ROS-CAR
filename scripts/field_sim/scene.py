"""Build a Webots field from a saved ROSCAR map: walls from the grid, their heights from the point cloud.

The floor is assumed flat and only occupied map cells become solid. Private maps, the car model and all
output stay in ignored folders."""
import argparse
from itertools import groupby
import json
from pathlib import Path
import shutil
import sys

import numpy as np
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'scripts/webots'))
import vehicle  # noqa: E402
import web3d  # noqa: E402

MODEL = ROOT/'artifacts/webots-indoor-refined-20261208/protos'
MAP = ROOT/'artifacts/map-join-1219/indoor_outdoor_both_doors_edited.yaml'
OUT = ROOT/'artifacts/field-sim'
AXLE_X = -.07  # rear axle in base_link, same estimate as the car's guard profile
LOW, HIGH, STEP, UNSEEN = .4, 2.6, .2, 1.
PEOPLE = 4


def read_map(path):
    cfg = yaml.safe_load(path.read_text())
    ox, oy, yaw = cfg['origin']
    if yaw or cfg['negate'] or cfg.get('mode', 'trinary') != 'trinary':
        raise ValueError('Expected an axis-aligned, non-inverted trinary map')
    with Image.open(path.with_name(cfg['image'])) as image:
        p = 1-np.flipud(np.asarray(image.convert('L')))/255.
    return cfg, p > cfg['occupied_thresh'], p < cfg['free_thresh'], (ox, oy), cfg['resolution']


def read_cloud(path):
    raw = path.read_bytes()
    end = raw.index(b'DATA binary\n')+12
    header = raw[:end].decode('ascii')
    if 'FIELDS x y z\n' not in header or 'SIZE 4 4 4\n' not in header:
        raise ValueError('Expected a binary float32 xyz cloud')
    return np.frombuffer(raw[end:], '<f4').reshape(-1, 3)


def wall_heights(occupied, cloud, origin, resolution):
    """Highest return within one cell of each wall cell, in steps so that equal columns can be merged."""
    rows, cols = occupied.shape
    top = np.full(occupied.shape, -np.inf)
    i, j = (np.floor((cloud[:, a]-origin[a])/resolution).astype(int) for a in (0, 1))
    keep = (i >= 0) & (i < cols) & (j >= 0) & (j < rows) & (cloud[:, 2] > 0) & (cloud[:, 2] <= HIGH)
    np.maximum.at(top, (j[keep], i[keep]), cloud[keep, 2])
    padded = np.pad(top, 1, constant_values=-np.inf)
    near = np.max([padded[1+a:1+a+rows, 1+b:1+b+cols] for a in (-1, 0, 1) for b in (-1, 0, 1)], axis=0)
    near = np.where(np.isfinite(near), np.clip(near, LOW, HIGH), UNSEEN)
    return np.where(occupied, np.ceil(near/STEP-1e-6).astype(int), 0)


def rectangles(levels):
    """Merge equal neighbours into boxes: (left, right, bottom, top, level)."""
    active = {}
    for row, values in enumerate([*levels, np.zeros(0, int)]):
        spans, edge = set(), 0
        for value, group in groupby(values):
            end = edge+len(list(group))
            if value:
                spans.add((edge, end, int(value)))
            edge = end
        for span in sorted(active.keys()-spans):
            yield span[0], span[1], active.pop(span), row, span[2]
        for span in sorted(spans-active.keys()):
            active[span] = row


def wall_quads(levels, origin, resolution):
    """Tops and exposed sides as quads, by height."""
    rows, cols = levels.shape
    meshes = {}

    def quad(points, level):
        meshes.setdefault(level, []).extend(points)

    def at(col, row, z):
        return origin[0]+col*resolution, origin[1]+row*resolution, z

    for left, right, bottom, top, level in rectangles(levels):
        z = level*STEP
        quad([at(left, bottom, z), at(right, bottom, z), at(right, top, z), at(left, top, z)], level)
    # Sides: one strip per run of cells whose neighbour is lower.
    padded = np.pad(levels, 1)
    for dr, dc in ((0, 1), (0, -1), (1, 0), (-1, 0)):
        other = padded[1+dr:1+dr+rows, 1+dc:1+dc+cols]
        face = np.where(levels > other, levels*100+other, 0)
        lines = face.T if dc else face
        for i, line in enumerate(lines):
            edge = 0
            for value, group in groupby(line):
                end = edge+len(list(group))
                if value:
                    high, low = value//100, value % 100
                    if dc:
                        col = i+(dc > 0)
                        ends = (col, edge), (col, end)
                        ends = ends if dc > 0 else ends[::-1]
                    else:
                        row = i+(dr > 0)
                        ends = (end, row), (edge, row)
                        ends = ends if dr > 0 else ends[::-1]
                    quad([at(*ends[0], low*STEP), at(*ends[1], low*STEP), at(*ends[1], high*STEP),
                          at(*ends[0], high*STEP)], high)
                edge = end
    return meshes


def wall_mesh(levels, origin, resolution):
    """One mesh per height: thousands of separate boxes render below real time."""
    meshes, shapes = wall_quads(levels, origin, resolution), []
    for level, corners in sorted(meshes.items()):
        shade = .10+.22*level*STEP/HIGH  # taller is lighter
        points = ', '.join('%.3f %.3f %.2f' % c for c in corners)
        index = ' '.join(f'{i} {i+1} {i+2} {i+3} -1' for i in range(0, len(corners), 4))
        shapes.append(f'Shape {{ appearance PBRAppearance {{ baseColor {shade:.2f} {shade*1.35:.2f} {shade*1.7:.2f} roughness 1 '
                      f'metalness 0 }}\n geometry IndexedFaceSet {{ coord Coordinate {{ point [ {points} ] }}\n '
                      f'coordIndex [ {index} ] }} }}')
    return '\n'.join(shapes), sum(len(c)//4 for c in meshes.values())


def smooth_heights(levels, reach=6):
    """For the web page only: the highest reading within 0.3 m, so gaps in the cloud do not notch the walls."""
    out = np.pad(levels, reach)
    for axis in (0, 1):
        out = np.max([np.roll(out, k, axis) for k in range(-reach, reach+1)], axis=0)
    return np.where(levels > 0, out[reach:-reach, reach:-reach], 0)


def person(name):
    return f'''DEF {name} Solid {{ name "{name}" translation 0 0 -5
  children [ Pose {{ translation 0 0 .75 children [ DEF BODY_{name} Shape {{ appearance PBRAppearance {{ baseColor .93 .42 .12 roughness 1 metalness 0 }}
    geometry Cylinder {{ radius .17 height 1.5 }} }} ] }}
    Pose {{ translation 0 0 1.62 children [ Shape {{ appearance PBRAppearance {{ baseColor .95 .78 .64 roughness 1 metalness 0 }}
    geometry Sphere {{ radius .12 }} }} ] }} ]
  boundingObject Pose {{ translation 0 0 .75 children [ Cylinder {{ radius .17 height 1.5 }} ] }} }}'''


def build(map_path=MAP, out=OUT):
    cfg, occupied, free, origin, r = read_map(map_path)
    levels = wall_heights(occupied, read_cloud(map_path.with_suffix('.pcd')), origin, r)
    rows, cols = occupied.shape
    seen = np.argwhere(occupied | free)
    (r0, c0), (r1, c1) = seen.min(0), seen.max(0)+1
    cx, cy = origin[0]+(c0+c1)*r/2, origin[1]+(r0+r1)*r/2
    width, depth = (c1-c0)*r+1, (r1-r0)*r+1
    world = [f'''#VRML_SIM R2025a utf8
EXTERNPROTO "../model/MiniAkmMid360.proto"
WorldInfo {{ basicTimeStep 8 coordinateSystem "ENU" title "ROSCAR field"
  contactProperties [ ContactProperties {{ material1 "floor" material2 "default" coulombFriction [ 0.9 ] }} ] }}
Viewpoint {{ orientation -0.4881 0.4881 0.7236 1.8888 position {cx:.2f} {cy-11:.2f} 26 fieldOfView .95 }}
Background {{ skyColor [ .78 .83 .87 ] }}
DirectionalLight {{ ambientIntensity .35 intensity 1.6 direction -.5 .7 -1 }}''']
    mesh, faces = wall_mesh(levels, origin, r)
    shapes, covered = [], np.zeros(occupied.shape, int)
    for left, right, bottom, top, _ in rectangles(occupied.astype(int)):  # height does not matter for the car
        covered[bottom:top, left:right] += 1
        shapes.append(f'Pose {{ translation {origin[0]+(left+right)*r/2:.4f} {origin[1]+(bottom+top)*r/2:.4f} .3 '
                      f'children [ Box {{ size {(right-left)*r:.4f} {(top-bottom)*r:.4f} .6 }} ] }}')
    np.testing.assert_array_equal(covered, occupied)
    world.append(f'Solid {{ locked TRUE name "walls" children [ {mesh} ]\n boundingObject Group {{ children [\n'
                 + '\n'.join(shapes)+' ] } }')
    world.append(f'''Solid {{ locked TRUE name "floor" contactMaterial "floor" translation {cx:.3f} {cy:.3f} -.025
  children [ Shape {{ appearance PBRAppearance {{ baseColor .45 .45 .42 roughness 1 metalness 0 }}
    geometry DEF FLOOR Box {{ size {width:.2f} {depth:.2f} .05 }} }} ] boundingObject USE FLOOR }}''')
    world += [person(f'PERSON_{i}') for i in range(PEOPLE)]
    world.append('''DEF CAR MiniAkmMid360 { translation 0 0 .0173 name "ROSCAR" controller "field" supervisor TRUE }
DEF GOAL Pose { translation 0 0 -5 children [ Shape { castShadows FALSE appearance PBRAppearance { baseColor .1 .75 .35 roughness 1 metalness 0 }
  geometry Cylinder { radius .12 height .004 } } ] }''')
    profile = vehicle.parameters()
    (out/'worlds').mkdir(parents=True, exist_ok=True)
    (out/'model').mkdir(exist_ok=True)
    model = vehicle.model_proto((MODEL/'MiniAkmMid360.proto').read_text(), profile)
    # 0.50 m/s with 33.181 mm tires needs >15 rad/s even before turning.
    model = vehicle.replace(model, 'maxVelocity 15.0', 'maxVelocity 18.0', 4)
    (out/'model/MiniAkmMid360.proto').write_text(model)
    if not (out/'model/meshes').exists():
        (out/'model/meshes').symlink_to(MODEL/'meshes', target_is_directory=True)
    cloud = read_cloud(map_path.with_suffix('.pcd'))
    quads = wall_quads(smooth_heights(levels), origin, r)
    triangles = web3d.write(out/'web3d.bin', out/'model/MiniAkmMid360.proto', [q for c in quads.values() for q in zip(*[iter(c)]*4)],
                            cloud[(cloud[:, 2] > -.1) & (cloud[:, 2] < HIGH)])
    (out/'worlds/field.wbt').write_text('\n'.join(world)+'\n')
    controller = out/'controllers/field'
    controller.mkdir(parents=True, exist_ok=True)
    for name in ('field.py', 'page.html'):
        shutil.copy2(Path(__file__).with_name(name), controller/name)
    (controller/'runtime.ini').write_text(f'[python]\nCOMMAND = {sys.executable}\n')
    (out/'vehicle.json').write_text(json.dumps(dict(profile, axle_x=AXLE_X, people=PEOPLE), indent=1))
    shutil.copy2(map_path, out/'map.yaml')
    shutil.copy2(map_path.with_name(cfg['image']), out/cfg['image'])
    shutil.copy2(map_path.with_suffix('.pcd'), out/'map.pcd')
    print(f'{width-1:.1f} x {depth-1:.1f} m, {occupied.sum()} wall cells, {faces} faces, {len(shapes)} collision boxes, '
          f'heights {levels[occupied].min()*STEP:.1f}-{levels.max()*STEP:.1f} m, {triangles} triangles for the page')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', type=Path, default=MAP)
    build(ap.parse_args().map.resolve())
