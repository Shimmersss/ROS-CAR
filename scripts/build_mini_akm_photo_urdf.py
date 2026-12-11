#!/usr/bin/env python3
"""Build the photo-reference mini_akm URDF and its meshes (requires numpy and mapbox-earcut)."""
import argparse
from itertools import accumulate
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import mapbox_earcut
import numpy as np

from build_mini_akm_mid360_urdf import (
    CHASSIS_TOP, LIDAR_ORIGIN_ABOVE_BASE, VENDOR, box_inertia,
    fixed_joint, prepare_chassis, shape, xyz,
)

DECK_THICKNESS = .0026
MIDDLE_DECK_TOP = .106
TOP_DECK_TOP = .161
LIDAR_X = -.038
LIDAR_YAW = -math.pi / 2
ALUMINUM = '.55 .58 .61 1'
STEEL = '.48 .51 .54 1'
BRASS = '.55 .33 .12 1'
DARK = '.026 .031 .036 1'
PCB = '.021 .22 .115 1'
WHITE = '.82 .84 .82 1'
RED = '.56 .022 .018 1'
POSTS = ((-.087, -.058), (-.087, .058), (.092, -.043), (.092, .043))


def outline(corners, fraction=.18):
    """Replace each polygon corner with a short quadratic curve."""
    points = []
    for i, point in enumerate(corners):
        previous, following = corners[i - 1], corners[(i + 1) % len(corners)]
        start = tuple(p + (q - p) * fraction for p, q in zip(point, previous))
        end = tuple(p + (q - p) * fraction for p, q in zip(point, following))
        for step in range(7):
            t = step / 6
            points.append(tuple((1 - t)**2 * a + 2 * t * (1 - t) * b + t*t*c
                                for a, b, c in zip(start, point, end)))
    return points


def slot(center, length, width, direction=0):
    """Rounded hole with an optional straight section between two semicircles."""
    radius = width / 2
    straight = (length - width) / 2
    cosine, sine = math.cos(direction), math.sin(direction)
    points = []
    for sign, begin in ((1, -math.pi / 2), (-1, math.pi / 2)):
        count = 12 if straight else 11
        for i in range(count):
            angle = begin + i * math.pi / 11
            x, y = sign * straight + radius * math.cos(angle), radius * math.sin(angle)
            points.append((center[0] + x * cosine - y * sine, center[1] + x * sine + y * cosine))
    return points


def write_stl(path, triangles):
    with path.open('wb') as stream:
        stream.write(b'ROSCAR photo-reference mesh'.ljust(80, b' '))
        stream.write(struct.pack('<I', len(triangles)))
        for a, b, c in triangles:
            stream.write(struct.pack('<12fH', 0., 0., 0., *a, *b, *c, 0))


def extrude(path, boundary, holes, thickness):
    # The boundary is CCW. Reverse each hole for consistent side wall normals.
    rings = [boundary, *(hole[::-1] for hole in holes)]
    points = np.asarray([point for ring in rings for point in ring], dtype=np.float64)
    ends = np.asarray(list(accumulate(map(len, rings))), dtype=np.uint32)
    faces = mapbox_earcut.triangulate_float64(points, ends).reshape(-1, 3)
    top = [(*point, thickness / 2) for point in points]
    bottom = [(*point, -thickness / 2) for point in points]
    triangles = []
    for a, b, c in faces:
        triangles.extend(((top[a], top[b], top[c]), (bottom[c], bottom[b], bottom[a])))
    first = 0
    for end in ends:
        for a in range(first, end):
            b = first if a + 1 == end else a + 1
            triangles.extend(((bottom[a], bottom[b], top[b]), (bottom[a], top[b], top[a])))
        first = int(end)
    write_stl(path, triangles)


def deck_mesh(output):
    corners = [(-.100, -.072), (-.031, -.072), (.030, -.052), (.113, -.052),
               (.124, -.042), (.124, .042), (.113, .052), (.030, .052),
               (-.031, .072), (-.100, .072), (-.106, .064), (-.106, -.064)]
    openings = [
        slot((-.085, 0), .034, .014, math.pi / 2),
        slot((.039, 0), .035, .014, math.pi / 2),
        slot((.106, 0), .017, .010),
    ]
    for side in (-1, 1):
        openings.extend([
            slot((-.062, side * .046), .032, .014),
            slot((.014, side * .047), .014, .014),
            slot((.065, side * .025), .012, .006),
        ])
    for x, spread in ((-.095, (.023, .039, .064)), (-.073, (.023, .063)),
                      (-.052, (.024, .063)), (-.023, (.021, .058)),
                      (-.004, (.027, .046)), (.021, (.023, .040)),
                      (.048, (.029, .043)), (.074, (.010, .043)),
                      (.097, (.023, .033)), (.114, (.018, .037))):
        for y in spread:
            openings.extend(slot((x, sign * y), .0042, .0042) for sign in (-1, 1))
    extrude(output / 'meshes/photo_deck.stl', outline(corners), openings, DECK_THICKNESS)


def visual_box(link, name, size, position, color, rpy=(0., 0., 0.)):
    visual = shape(link, 'visual', name, 'box', {'size': xyz(size)}, position, color)
    visual.find('origin').set('rpy', xyz(rpy))


def cylinder(link, name, radius, length, position, color, rpy=(0., 0., 0.), kind='visual'):
    node = shape(link, kind, name, 'cylinder', {'radius': str(radius), 'length': str(length)},
                 position, color)
    node.find('origin').set('rpy', xyz(rpy))


def add_decks(robot, output):
    deck_mesh(output)
    for name, height, lower in (('middle_deck', MIDDLE_DECK_TOP, CHASSIS_TOP),
                                ('top_deck', TOP_DECK_TOP, MIDDLE_DECK_TOP)):
        link = ET.SubElement(robot, 'link', name=name)
        fixed_joint(robot, name + '_joint', 'base_link', name, (0., 0., height))
        box_inertia(link, .18, (.224, .14, .04), (0., 0., -.009))
        shape(link, 'visual', name + '_aluminum', 'mesh', {'filename': 'meshes/photo_deck.stl'},
              (0., 0., -DECK_THICKNESS / 2), ALUMINUM)
        # Two boxes approximate the tapered outline of the perforated sheet.
        for part, size, x in (('rear', (.107, .144, DECK_THICKNESS), -.0525),
                              ('nose', (.123, .104, DECK_THICKNESS), .0625)):
            shape(link, 'collision', part, 'box', {'size': xyz(size)},
                  (x, 0., -DECK_THICKNESS / 2))
        post_length = height - lower - DECK_THICKNESS
        for i, (x, y) in enumerate(POSTS):
            post_center = (x, y, -DECK_THICKNESS - post_length / 2)
            cylinder(link, f'{name}_post_{i}', .0038, post_length, post_center, STEEL)
            cylinder(link, f'post_{i}', .0038, post_length, post_center, None, kind='collision')
            cylinder(link, f'{name}_washer_{i}', .0044, .001, (x, y, .0005), STEEL)
            cylinder(link, f'{name}_bolt_{i}', .0026, .0012, (x, y, .0014), BRASS)


def cable(link, name, points, radius, color):
    for i, (start, end) in enumerate(zip(points, points[1:])):
        dx, dy, dz = (b - a for a, b in zip(start, end))
        center = tuple((a + b) / 2 for a, b in zip(start, end))
        length = math.sqrt(dx*dx + dy*dy + dz*dz)
        rpy = (0., math.atan2(math.hypot(dx, dy), dz), math.atan2(dy, dx))
        cylinder(link, f'{name}_{i}', radius, length, center, color, rpy)
    for i, point in enumerate(points[1:-1]):
        shape(link, 'visual', f'{name}_bend_{i}', 'sphere', {'radius': str(radius)}, point, color)


def add_electronics(robot):
    lower = ET.SubElement(robot, 'link', name='compute_tray')
    fixed_joint(robot, 'compute_tray_joint', 'base_link', 'compute_tray', (0., 0., CHASSIS_TOP))
    box_inertia(lower, .25, (.102, .087, .034), (-.033, 0., .018))
    shape(lower, 'collision', 'computer_envelope', 'box', {'size': '.100 .088 .045'},
          (-.037, 0., .0225))
    shape(lower, 'collision', 'front_module_envelope', 'box', {'size': '.053 .060 .010'},
          (.060, 0., .025))
    visual_box(lower, 'jetson_base', (.100, .084, .008), (-.037, 0., .005), DARK)
    visual_box(lower, 'jetson_board', (.094, .076, .002), (-.036, 0., .011), PCB)
    visual_box(lower, 'jetson_heatsink', (.078, .069, .016), (-.041, 0., .020), DARK)
    for i in range(13):
        visual_box(lower, f'jetson_heatsink_fin_{i}', (.0025, .068, .005),
                   (-.077 + .006*i, 0., .030), DARK)
    visual_box(lower, 'fan_case', (.042, .042, .009), (-.041, 0., .037), DARK)
    cylinder(lower, 'fan_hub', .008, .003, (-.041, 0., .043), STEEL)
    for y in (-.041, .041):
        for i in range(3):
            visual_box(lower, f'jetson_socket_{y}_{i}', (.011, .009, .010),
                       (-.070 + .015*i, y, .019), STEEL)
    visual_box(lower, 'front_module', (.053, .060, .009), (.060, 0., .025), DARK)
    cylinder(lower, 'front_module_ring', .022, .004, (.062, 0., .031), DARK)
    for x in (.039, .081):
        for y in (-.025, .025):
            cylinder(lower, f'front_module_post_{x}_{y}', .0022, .024, (x, y, .012), BRASS)

    upper = ET.SubElement(robot, 'link', name='control_board')
    fixed_joint(robot, 'control_board_joint', 'middle_deck', 'control_board', (-.043, 0., 0.))
    box_inertia(upper, .085, (.066, .090, .018), (0., 0., .013))
    shape(upper, 'collision', 'pcb_envelope', 'box', {'size': '.065 .088 .016'},
          (0., 0., .021))
    visual_box(upper, 'green_pcb', (.064, .087, .002), (0., 0., .015), PCB)
    visual_box(upper, 'daughterboard', (.041, .055, .002), (-.004, -.006, .023), PCB)
    visual_box(upper, 'microcontroller', (.018, .016, .003), (-.003, -.003, .026), DARK)
    for x in (-.027, .027):
        for y in (-.036, .036):
            cylinder(upper, f'brass_pcb_post_{x}_{y}', .0023, .014, (x, y, .007), BRASS)
    for i in range(4):
        visual_box(upper, f'pico_connector_{i}', (.007, .012, .006),
                   (-.029, -.032 + .020*i, .019), WHITE)
    for i in range(9):
        visual_box(upper, f'gold_pin_{i}', (.001, .003, .003),
                   (-.020 + .004*i, .027, .019), BRASS)
    visual_box(upper, 'power_terminal', (.012, .014, .011), (.017, .037, .021), '.015 .28 .58 1')
    visual_box(upper, 'usb_socket', (.012, .009, .004), (.019, -.038, .019), STEEL)
    visual_box(upper, 'blue_side_module', (.049, .021, .010), (-.006, -.057, .010), '.023 .085 .32 1')
    for i in range(6):
        start_y = -.018 + .0021*i
        cable(upper, f'white_ribbon_{i}', [
            (-.032, start_y, .019), (-.046, start_y, .009), (-.052, start_y, -.017),
            (-.044, start_y, -.037), (-.025, start_y, -.037)], .00083, WHITE)
    cable(upper, 'usb_lead', [(.021, .042, .021), (.041, .055, .016), (.046, .065, .003),
                             (.037, .068, -.018), (.015, .058, -.029), (-.004, .048, -.033)],
          .0019, WHITE)
    for name, offset, color in (('red', 0., RED), ('black', .004, DARK)):
        cable(upper, f'power_lead_{name}',
              [(.022, .041, .020 + offset), (.030, .053, .010 + offset),
               (.016, .061, -.007 + offset), (-.005, .055, -.027 + offset)], .00115, color)


def add_mid360(robot, output):
    housing = ET.SubElement(robot, 'link', name='mid360_housing')
    fixed_joint(robot, 'mid360_housing_joint', 'top_deck', 'mid360_housing',
                (LIDAR_X, 0., 0.), (0., 0., LIDAR_YAW))
    box_inertia(housing, .265, (.065, .065, .060), (0., 0., .028))
    shape(housing, 'collision', 'mid360_envelope', 'box', {'size': '.065 .065 .060'}, (0., 0., .030))
    square = outline([(-.0325, -.0325), (.0325, -.0325), (.0325, .0325), (-.0325, .0325)], .095)
    extrude(output / 'meshes/mid360_base.stl', square, [], .004)
    shape(housing, 'visual', 'mid360_base_flange', 'mesh', {'filename': 'meshes/mid360_base.stl'},
          (0., 0., .002), STEEL)
    visual_box(housing, 'mid360_fin_core', (.059, .045, .027), (0., 0., .0175), '.095 .11 .13 1')
    for i, x in enumerate(np.linspace(-.030, .030, 9)):
        visual_box(housing, f'mid360_fin_{i}', (.0041, .0645, .0281),
                   (x, 0., .01805), STEEL)
    cylinder(housing, 'mid360_bezel', .0256, .0068, (0., 0., .034), ALUMINUM)
    for i in range(44):
        angle = i * math.tau / 44
        visual_box(housing, f'bezel_rib_{i}', (.001, .0011, .005),
                   (.0254 * math.cos(angle), .0254 * math.sin(angle), .034), STEEL,
                   (0., 0., angle))
    shape(housing, 'visual', 'mid360_optical_dome', 'sphere', {'radius': '.023'},
          (0., 0., .037), '.017 .09 .19 1')
    cylinder(housing, 'mid360_top_badge', .006, .0008, (0., 0., .0596), DARK)
    for name, radius, length, x, color in (
            ('socket', .0078, .003, -.0335, STEEL),
            ('plug_collar', .0071, .009, -.039, BRASS),
            ('plug_boot', .006, .012, -.049, DARK),
            ('plug_relief', .0047, .006, -.057, DARK)):
        cylinder(housing, 'mid360_' + name, radius, length, (x, 0., .017), color,
                 (0., math.pi / 2, 0.))
    cable(housing, 'mid360_cable', [
        (-.059, 0., .017), (-.071, .002, .016), (-.081, .008, .010),
        (-.087, .015, -.002), (-.088, .023, -.018), (-.084, .026, -.035),
        (-.072, .029, -.048)], .0031, DARK)
    ET.SubElement(robot, 'link', name='mid360')
    fixed_joint(robot, 'mid360_optical_joint', 'mid360_housing', 'mid360',
                (0., 0., LIDAR_ORIGIN_ABOVE_BASE))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='Output directory for the URDF and its meshes')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(VENDOR / 'urdf/mini_akm_robot.urdf')
    robot = tree.getroot()
    robot.set('name', 'mini_akm_mid360_photo')
    robot.insert(0, ET.Comment(' Photo-reference geometry. Dimensions and sensor pose are estimates. '))
    prepare_chassis(robot, args.output, replace_controller=True)
    for link_name, color in (('base_link', ALUMINUM), ('front_link', DARK),
                             ('left_link', STEEL), ('right_link', STEEL)):
        material = robot.find(f'link[@name="{link_name}"]/visual/material')
        material.set('name', link_name + '_finish')
        material.find('color').set('rgba', color)
    add_decks(robot, args.output)
    add_electronics(robot)
    add_mid360(robot, args.output)
    ET.indent(tree, space='  ')
    path = args.output / 'mini_akm_mid360_photo.urdf'
    tree.write(path, encoding='utf-8', xml_declaration=True)
    print(path.resolve())


if __name__ == '__main__':
    main()
