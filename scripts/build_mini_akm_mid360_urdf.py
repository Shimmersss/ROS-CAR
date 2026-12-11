#!/usr/bin/env python3
"""Build a portable, simulation-only mini_akm URDF with a centered MID360."""
import argparse
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
VENDOR = ROOT / 'JP6.2_wheeltec_ros2_src_20260903/wheeltec_robot_urdf/wheeltec_robot_urdf'
REAR_HUB_Z = 0.0162
WHEEL_RADIUS = 0.033181
CHASSIS_TOP = 0.0515
PLATE_BOTTOM = 0.120
PLATE_THICKNESS = 0.005
LIDAR_X = 0.002
LIDAR_ORIGIN_ABOVE_BASE = 0.047
WHEELS = {'lb_link', 'rb_link', 'lf_link', 'rf_link'}


def xyz(values):
    return ' '.join(f'{value:.9g}' for value in values)


def fixed_joint(robot, name, parent, child, position, rpy=(0., 0., 0.)):
    joint = ET.SubElement(robot, 'joint', name=name, type='fixed')
    ET.SubElement(joint, 'parent', link=parent)
    ET.SubElement(joint, 'child', link=child)
    ET.SubElement(joint, 'origin', xyz=xyz(position), rpy=xyz(rpy))


def shape(link, kind, name, geometry, attributes, position, color=None):
    node = ET.SubElement(link, kind, name=name)
    ET.SubElement(node, 'origin', xyz=xyz(position), rpy='0 0 0')
    ET.SubElement(ET.SubElement(node, 'geometry'), geometry, attributes)
    if color:
        material = ET.SubElement(node, 'material', name=name)
        ET.SubElement(material, 'color', rgba=color)
    return node


def box(link, name, size, position, color):
    for kind in ('visual', 'collision'):
        shape(link, kind, name, 'box', {'size': xyz(size)}, position,
              color if kind == 'visual' else None)


def box_inertia(link, mass, size, center):
    sx, sy, sz = size
    properties = ET.SubElement(link, 'inertial')
    ET.SubElement(properties, 'origin', xyz=xyz(center), rpy='0 0 0')
    ET.SubElement(properties, 'mass', value=str(mass))
    ET.SubElement(properties, 'inertia', ixy='0', ixz='0', iyz='0',
                  ixx=str(mass * (sy * sy + sz * sz) / 12),
                  iyy=str(mass * (sx * sx + sz * sz) / 12),
                  izz=str(mass * (sx * sx + sy * sy) / 12))


def prepare_chassis(robot, output, *, replace_controller=False):
    removed_links = {'camera_link', 'laser_link'}
    if replace_controller:
        removed_links.add('controller_link')
    drive = {link.get('name'): link for link in robot.findall('link')}
    for name in removed_links:
        robot.remove(drive.pop(name))
    for joint in robot.findall('joint'):
        child = joint.find('child').get('link')
        if child in removed_links:
            robot.remove(joint)
        elif child in ('lf_link', 'rf_link'):
            # Match the previous simulation's level contact plane for equal-radius tires.
            origin = joint.find('origin')
            x, y, z = map(float, origin.get('xyz').split())
            origin.set('xyz', xyz((x, y, z + .0052)))
        elif joint.get('type') == 'revolute':
            # The vendor describes the joint range but sets both actuator limits to zero.
            joint.find('limit').attrib.update(effort='2', velocity='3')

    mesh_dir = output / 'meshes'
    mesh_dir.mkdir(exist_ok=True)
    for name, link in drive.items():
        if name in WHEELS:
            link.remove(link.find('collision'))
            collision = shape(link, 'collision', 'tire', 'cylinder',
                              {'radius': str(WHEEL_RADIUS), 'length': '0.026'}, (0., 0., 0.))
            collision.find('origin').set('rpy', xyz((math.pi / 2, 0., 0.)))
        for mesh in link.iter('mesh'):
            relative = mesh.get('filename').removeprefix('package://wheeltec_robot_urdf/')
            source = VENDOR / relative
            shutil.copyfile(source, mesh_dir / source.name)
            mesh.set('filename', f'meshes/{source.name}')
        if name in WHEELS:
            link.find('visual/material').set('name', 'tires')
            link.find('visual/material/color').set('rgba', '0.07 0.08 0.10 1')

    robot.insert(0, ET.Element('link', name='base_footprint'))
    fixed_joint(robot, 'footprint_joint', 'base_footprint', 'base_link',
                (0., 0., WHEEL_RADIUS - REAR_HUB_Z))


def add_lidar(robot):
    # Plate clears the controller's CAD envelope with mounting space underneath.
    plate = ET.SubElement(robot, 'link', name='mid360_mount')
    plate_size = (.130, .130, PLATE_THICKNESS)
    metal = '.31 .36 .41 1'
    box(plate, 'top_plate', plate_size, (0., 0., PLATE_THICKNESS / 2), metal)
    post_height = PLATE_BOTTOM - CHASSIS_TOP
    for index, (x, y) in enumerate(((.052, .049), (.052, -.049), (-.039, -.060))):
        box(plate, f'standoff_{index}', (.008, .008, post_height), (x, y, -post_height / 2), metal)
    # Effective inertia of the assumed plate and standoffs for simulation.
    box_inertia(plate, .26, plate_size, (0., 0., -.005))
    fixed_joint(robot, 'mid360_mount_joint', 'base_link', 'mid360_mount', (LIDAR_X, 0., PLATE_BOTTOM))

    # This physical link has its origin at the installation surface.
    housing = ET.SubElement(robot, 'link', name='mid360_housing')
    size = (.065, .065, .060)
    box_inertia(housing, .265, size, (0., 0., .030))
    shape(housing, 'collision', 'mid360_envelope', 'box', {'size': xyz(size)}, (0., 0., .030))
    shape(housing, 'visual', 'mid360_body', 'box', {'size': '.065 .065 .0395'},
          (0., 0., .01975), '.32 .34 .36 1')
    shape(housing, 'visual', 'mid360_bezel', 'cylinder', {'radius': '.025', 'length': '.004'},
          (0., 0., .040), '.12 .14 .16 1')
    shape(housing, 'visual', 'mid360_window', 'sphere', {'radius': '.022'},
          (0., 0., .038), '.04 .11 .15 1')
    fixed_joint(robot, 'mid360_housing_joint', 'mid360_mount', 'mid360_housing', (0., 0., PLATE_THICKNESS))

    # Point-cloud origin O from the Livox dimensional drawing, not the housing base.
    ET.SubElement(robot, 'link', name='mid360')
    fixed_joint(robot, 'mid360_optical_joint', 'mid360_housing', 'mid360',
                (0., 0., LIDAR_ORIGIN_ABOVE_BASE))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='Directory for the URDF and its relative meshes')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(VENDOR / 'urdf/mini_akm_robot.urdf')
    robot = tree.getroot()
    robot.set('name', 'mini_akm_mid360')
    robot.insert(0, ET.Comment(' Local simulation model. Mount location and actuator limits are estimates. '))
    prepare_chassis(robot, args.output)
    add_lidar(robot)
    ET.indent(tree, space='  ')
    path = args.output / 'mini_akm_mid360.urdf'
    tree.write(path, encoding='utf-8', xml_declaration=True)
    print(path.resolve())


if __name__ == '__main__':
    main()
