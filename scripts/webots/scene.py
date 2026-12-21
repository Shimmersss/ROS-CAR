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
    template = (MODEL/'worlds/kth_measured_drive.wbt').read_text()
    world.append('''DEF BENCHMARK_CAR MiniAkmMid360 {
  translation .069657 0 .0173
  name "ROSCAR mini_akm"
  controller "benchmark"
  supervisor TRUE
}''')
    world.append(template[template.index('DEF CAR_INDICATOR Pose'):])
    (OUT/'worlds').mkdir(parents=True, exist_ok=True)
    profile = vehicle.parameters()
    (OUT/'vehicle.json').write_text(json.dumps(profile, indent=2))
    generated = OUT/'measured'
    generated.mkdir(exist_ok=True)
    proto = 'MiniAkmMid360.proto'
    model = vehicle.model_proto((MODEL/'protos'/proto).read_text(), profile)
    if os.getenv('WEBOTS_SPEED') == 'dynamic':
        # 0.50 m/s with 33.181 mm tires needs >15 rad/s even before turning.
        model = vehicle.replace(model, 'maxVelocity 15.0', 'maxVelocity 18.0', 4)
    (generated/proto).write_text(model)
    if not (generated/'meshes').exists():
        (generated/'meshes').symlink_to(MODEL/'protos/meshes', target_is_directory=True)
    world[0] = world[0].replace('../protos/', '../measured/')
    (OUT/'worlds/roscar.wbt').write_text('\n'.join(world))
    controller = OUT/'controllers/benchmark'
    shutil.copytree(MODEL/'controllers/benchmark', controller, dirs_exist_ok=True,
                    ignore=shutil.ignore_patterns('__pycache__', 'runtime.ini'))
    (controller/'runtime.ini').write_text(f'[python]\nCOMMAND = {sys.executable}\n')
    # Hook only the generated Webots supervisor, never a ROS client.
    bench = controller/'benchmark.py'
    text = vehicle.drive(bench.read_text(), profile)

    def insert(after, extra):
        nonlocal text
        if text.count(after) != 1:
            raise ValueError('Unexpected local Webots benchmark version')
        text = text.replace(after, after+'\n'+extra)

    text = vehicle.replace(text, 'status, ready = json.loads(packet)',
                           'status, ready, display = json.loads(packet)')
    text = vehicle.replace(text, '    frame = 0', f"""    frame = 0
    scene_boxes = {boxes!r}
    run_dir = Path(os.environ['WEBOTS_OUTPUT_DIR'])
    stream = (run_dir/'display.jsonl').open('w', buffering=1)
    last_display = -1.""")
    if scenario in MOTIONS:
        shutil.copy2(ROOT/'scripts/webots/moving_box.py', controller/'moving_box.py')
        text = 'from moving_box import lateral\n' + text
        insert('        now = robot.getTime()', f"""        if first is not None:
            dt = now-first
            y_box = lateral(dt, {scenario!r})
            robot.getFromDef('BOX_0').getField('translation').setSFVec3f([1.55, y_box, .775])""")
    if os.getenv('WEBOTS_TRIAL') == '1':
        insert('        panel.update(estimate, target, state, status, ready, handled_map_command)',
               """        if now > 150:
            robot.simulationQuit(1)
            return
        if os.getenv('WEBOTS_TRIAL') == '1' and ready and now > 7 and not count and not handled_map_command:
            panel.send_goal([3.1, 0.0])""")
        insert('            reported = True', """            robot.simulationQuit(0)
            return""")
    text = vehicle.replace(text, '        panel.update(estimate, target, state, status, ready, handled_map_command)',
        f"""        if now-last_display >= .095:
            last_display = now
            boxes = [list(b[:4]) for b in scene_boxes]
            if {scenario in MOTIONS} and first is not None:
                boxes[0][1] = y_box
            display.update(run=run_dir.name, scene={scenario!r}, controller=os.environ['WEBOTS_CONTROLLER'],
                           boxes=boxes, time=round(now, 3), truth=[x,y,yaw], speed=speed, cmd=v,
                           contacts=sum(c.point[2] > .009 for c in body.getContactPoints(True)),
                           state=state, target=target, estimate=estimate, ready=ready)
            stream.write(json.dumps(display, allow_nan=False)+chr(10))
            with panel.lock:
                panel.display = display
        panel.update(estimate, target, state, status, ready, handled_map_command)""")
    bench.write_text(text)
    ui = controller/'minimap.py'
    ui.write_text(ui.read_text().replace('精细车间 · Webots', 'ROSCAR · 走廊仿真'))
    ui.write_text(vehicle.replace(ui.read_text(), "        if self.path == '/':", """        if self.path == '/live':
            self.send_data(200, Path(__file__).with_name('live.html').read_bytes(), 'text/html; charset=utf-8')
            return
        if self.path == '/display':
            with self.panel.lock:
                data = dict(getattr(self.panel, 'display', {}))
            self.send_json(200, data)
            return
        if self.path == '/':"""))
    shutil.copy2(MAP, OUT/'map.yaml')
    shutil.copy2(pgm, OUT/pgm.name)
    from archive_live import page
    (controller/'live.html').write_text(page())
    html = controller/'minimap.html'
    html.write_text(html.read_text().replace('560px', '1180px').replace('640 / Math.max', '1456 / Math.max'))
    cloud = surfaces(wall, free, r, cfg['origin'], height)
    binary_cloud(OUT/'scene.pcd', cloud)
    print(f'{cols}x{rows}, {wall.sum()} occupied cells, {len(world)-3} boxes, {len(cloud)} reference points')


if __name__ == '__main__':
    build()
