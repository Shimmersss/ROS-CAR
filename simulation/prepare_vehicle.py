#!/usr/bin/env python3
"""Build the shared Webots vehicle without depending on a vendor ROS workspace.

The procedural chassis and the optional local CAD files only supply visual
children. Both use the same calibrated joints, masses, sensors and collisions.
"""
import hashlib
import math
import os
from pathlib import Path
import shutil
from string import Template
from tempfile import TemporaryDirectory

ASSETS = Path(__file__).resolve().parent / 'vehicle'
DEFAULT_OUTPUT = ASSETS.parents[1] / 'artifacts/sim-assets/protos'
PROTO = 'MiniAkmMid360.proto'
# Optional visuals from wheeltec_robot_urdf/meshes/mini_akm_robot_meshes.
# Only the hashes of the eight parts used on the original bench are tracked.
MESH_HASHES = {
    'base_link': '9d12782b91d020d7ddff2fc197768ddf682870e0c324a73f370c1785b9cb8328',
    'front_link': 'a91b69e5985713d809dea31ca7081bf425e3670c8cef26bca7ec189d1c6bc95b',
    'lb_link': '023ba9913d4926491dfdeb23c1d4a1e41ea629df37f18b7ea4c36e6d956b03af',
    'rb_link': 'd6795fff68f02663f124a46ece524e1765e69204640376966d2e6fbc276dea18',
    'lf_link': '9ee19670613343188d90928e967658f39b5f8cb2be4b19fedb4fb93b26a955e1',
    'rf_link': 'd1fb1f2e17d1c4ab27844a03031f84fabf76008d936c22a190a88fa450d191d3',
    'left_link': '8af1b05c3bf3be2f21c42ba2b3fcbf015e946a365f31431b7cfef1a1f45aa9f9',
    'right_link': '6f91d641cfde268fc5a4a141eba92812a2e93c637940a9aa4fd7d53d62af57c2',
}
ALUMINIUM = '.55 .58 .61'
STEEL = '.48 .51 .54'
DARK = '.026 .031 .036'
TIRE = '.07 .08 .10'
BRASS = '.55 .33 .12'
AXLE = '1 0 0 1.570796'


def shape(geometry, color):
    return (f'Shape {{ appearance PBRAppearance {{ baseColor {color} roughness 1 metalness 0 }} '
            f'geometry {geometry} }}')


def metres(mm):
    return ' '.join(f'{x / 1000:.7f}' for x in mm)


def pose(position, geometry, color, rotation=''):
    turn = f' rotation {rotation}' if rotation else ''
    return f'Pose {{ translation {metres(position)}{turn} children [ {shape(geometry, color)} ] }}'


def box(position, dimensions, color, rotation=''):
    return pose(position, f'Box {{ size {metres(dimensions)} }}', color, rotation)


def cylinder(position, radius, length, color, rotation=''):
    return pose(position, f'Cylinder {{ radius {radius/1000} height {length/1000} }}', color, rotation)


def wheel():
    # Webots cylinders are aligned with Z. The wheel spins about its local Y axis.
    parts = [cylinder((0, 0, 0), 31.4, 22, TIRE, AXLE)]
    for i in range(36):
        angle = i * math.tau / 36
        parts.append(box((32 * math.sin(angle), 0, 32 * math.cos(angle)),
                         (3.4, 22.8, 2.2), DARK, f'0 1 0 {angle:.7f}'))
    for side in (-1, 1):
        parts.extend([cylinder((0, side*11, 0), 20, 1, STEEL, AXLE),
                      cylinder((0, side*11.5, 0), 17.5, 1, DARK, AXLE),
                      cylinder((0, side*12.5, 0), 6, 2, BRASS, AXLE)])
        for i in range(3):
            parts.append(box((0, side*12, 0), (4, 1.5, 36), ALUMINIUM, f'0 1 0 {i*math.pi/3:.7f}'))
    return '\n'.join(parts)


def procedural_visuals():
    # All dimensions below are in mm. The deck, Jetson and MID360 sit above
    # the chassis at z = 51.5 mm. Keep the steering and wheel graphics local.
    chassis = [box((0, 0, 48), (205, 114, 7), ALUMINIUM),
               box((-4, 0, 3), (188, 98, 6), STEEL),
               box((-29, 0, 25), (124, 78, 37), DARK),
               box((59, 0, 26), (40, 51, 31), DARK),
               box((111, 0, 12), (65, 34, 12), STEEL)]
    bumper = [box((0, 0, 0), (41, 142, 16), DARK),
              box((20, 0, 3), (4, 120, 4), STEEL)]
    parts = {}
    for sign, name in ((1, 'left_link'), (-1, 'right_link')):
        chassis.extend([box((-27, 44*sign, 25), (124, 6, 39), ALUMINIUM),
                        cylinder((-70, 55*sign, 16), 14, 27, DARK, AXLE),
                        cylinder((-70, 65*sign, 16), 6, 19, STEEL, AXLE)])
        for x in (-87, -5, 92):
            chassis.append(cylinder((x, 44*sign, 25), 3.8, 43, BRASS))
        bumper.append(box((19, 52*sign, 3), (5, 19, 7), '.9 .47 .06'))
        parts[name] = '\n'.join([cylinder((0, 0, 0), 6, 27, STEEL),
                                 box((0, 9*sign, -6), (15, 14, 12), ALUMINIUM),
                                 cylinder((0, 16*sign, -6), 5, 12, STEEL, AXLE)])
    parts.update(base_link='\n'.join(chassis), front_link='\n'.join(bumper))
    # Share immutable visual geometry only. The four motors remain independent.
    parts['lb_link'] = 'DEF ROSCAR_WHEEL Group { children [\n' + wheel() + '\n] }'
    for name in ('rb_link', 'lf_link', 'rf_link'):
        parts[name] = 'USE ROSCAR_WHEEL'
    return parts


def local_visuals(directory, meshes):
    colors = {'base_link': ALUMINIUM, 'front_link': DARK, 'left_link': STEEL, 'right_link': STEEL}
    parts = {}
    for name, checksum in MESH_HASHES.items():
        source = directory / f'{name}.STL'
        contents = source.read_bytes()
        if hashlib.sha256(contents).hexdigest() != checksum:
            raise ValueError(f'Unexpected WHEELTEC_MESH_DIR file (SHA-256 mismatch): {source}')
        meshes[source.name] = contents
        parts[name] = shape(f'Mesh {{ url "meshes/{source.name}" }}', colors.get(name, TIRE))
    return parts


def prepare(output: Path | None = None) -> Path:
    """Create the uncalibrated PROTO. vehicle.model_proto applies the measured profile next."""
    output = DEFAULT_OUTPUT if output is None else Path(output)
    meshes = {name: (ASSETS / name).read_bytes() for name in ('photo_deck.stl', 'mid360_base.stl')}
    directory = os.environ.get('WHEELTEC_MESH_DIR')
    parts = local_visuals(Path(directory).expanduser(), meshes) if directory else procedural_visuals()
    text = Template((ASSETS / (PROTO + '.in')).read_text()).substitute(parts)
    destination = output / 'meshes'
    destination.mkdir(parents=True, exist_ok=True)
    # Never expose a partly written file when two scenes start concurrently.
    with TemporaryDirectory(dir=output) as temp:
        for name, contents in meshes.items():
            staged = Path(temp) / name
            staged.write_bytes(contents)
            staged.replace(destination / name)
        staged = Path(temp) / PROTO
        staged.write_text(text)
        staged.replace(output / PROTO)
    return output


def link_meshes(target: Path, model_dir: Path):
    """Replace stale absolute bench links with a relative link that moves with the checkout."""
    src_dir = model_dir / 'meshes'
    source = os.path.relpath(src_dir, target.parent)
    if target.is_symlink():
        if os.readlink(target) == source:
            return
        target.unlink()
    elif target.exists():
        shutil.rmtree(target)
    try:
        target.symlink_to(source, target_is_directory=True)
    except OSError:
        shutil.copytree(src_dir, target)


if __name__ == '__main__':
    print(prepare() / PROTO)
