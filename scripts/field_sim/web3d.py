"""Bake the Webots car model, the walls and a human figure into one binary mesh for the web page.

File: uint32 header length, JSON header, then vertices (float32 x y z, uint8 r g b kind), then the lidar map points.
kind: 255 plain, 1 wall, 3 clothing tinted by the page."""
import json
import math
from pathlib import Path
import re

import numpy as np

TOKEN = re.compile(r'"[^"]*"|[{}\[\]]|[^\s{}\[\]",#]+|#[^\n]*')
NUMBER = re.compile(r'[-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?$')


def parse(text):
    """VRML body to nested dicts, enough for this PROTO."""
    tokens = [t for t in TOKEN.findall(text) if not t.startswith('#')]
    names, i = {}, 0

    def value():
        nonlocal i
        t = tokens[i]
        if t == '[':
            i += 1
            out = []
            while tokens[i] != ']':
                out.append(value())
            i += 1
            return out
        if t == 'IS':
            i += 2
            return None
        if t == 'USE':
            i += 2
            return names[tokens[i-1]]
        name = None
        if t == 'DEF':
            name, i = tokens[i+1], i+2
            t = tokens[i]
        if i+1 < len(tokens) and tokens[i+1] == '{':
            i += 2
            node = {'type': t}
            while tokens[i] != '}':
                field = tokens[i]
                i += 1
                node[field] = value()
            i += 1
            if name:
                names[name] = node
            return node
        if NUMBER.match(t):
            out = []
            while NUMBER.match(tokens[i]):
                out.append(float(tokens[i]))
                i += 1
            return out
        i += 1
        return t.strip('"')

    i = next(k for k in range(len(tokens)) if tokens[k] == 'Robot' and tokens[k+1] == '{')
    return value()


def matrix(node):
    m = np.eye(4)
    m[:3, 3] = node.get('translation') or (0, 0, 0)
    x, y, z, a = node.get('rotation') or (0, 0, 1, 0)
    n = math.sqrt(x*x+y*y+z*z) or 1.
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])/n
    m[:3, :3] = np.eye(3)+math.sin(a)*k+(1-math.cos(a))*k@k
    return m


def stl(path, cell=.0012):
    """Binary STL as triangles, with vertices snapped to a grid so that invisible detail collapses."""
    raw = path.read_bytes()
    n = int.from_bytes(raw[80:84], 'little')
    data = np.frombuffer(raw, np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]), n, 84)['v']
    keys = np.round(data/cell).astype(int)
    keep = ((keys[:, 0] != keys[:, 1]).any(1) & (keys[:, 1] != keys[:, 2]).any(1) & (keys[:, 0] != keys[:, 2]).any(1))
    _, first = np.unique(np.sort(keys[keep].view([('', int)]*3).reshape(-1, 3), axis=1), axis=0, return_index=True)
    return keys[keep][first]*cell


def box(size):
    x, y, z = (np.asarray(size)/2)
    c = np.array([(a, b, d) for a in (-x, x) for b in (-y, y) for d in (-z, z)])
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    return np.array([c[[q[a], q[b], q[d]]] for q in quads for a, b, d in ((0, 1, 2), (0, 2, 3))])


def grid(rings):
    """Triangles between rings of equal length."""
    r = np.asarray(rings, float)
    a, b = r[:-1], r[1:]
    an, bn = np.roll(a, -1, 1), np.roll(b, -1, 1)
    return np.concatenate([np.stack([a, an, bn], 2).reshape(-1, 3, 3), np.stack([a, bn, b], 2).reshape(-1, 3, 3)])


def ring(radius, z, n=14, squash=1.):
    t = np.arange(n)*2*math.pi/n
    return np.column_stack([radius*squash*np.cos(t), radius*np.sin(t), np.full(n, z)])


def cylinder(radius, height):
    h = height/2
    return grid([ring(1e-6, -h), ring(radius, -h), ring(radius, h), ring(1e-6, h)])


def ball(rx, ry, rz, n=12, m=9, low=-1.):
    angles = np.linspace(math.asin(low), math.pi/2, m)
    return grid([ring(max(1e-6, math.cos(a)), math.sin(a), n) for a in angles])*(rx, ry, rz)


def limb(a, b, ra, rb, squash=1.):
    """Rounded limb between two points; squash flattens it front to back."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    length, up = np.linalg.norm(b-a), (b-a)/np.linalg.norm(b-a)
    cap = np.linspace(0, math.pi/2, 5)
    rings = [ring(max(1e-6, ra*math.sin(t)), -ra*math.cos(t), 14, squash) for t in cap]
    rings += [ring(max(1e-6, rb*math.cos(t)), length+rb*math.sin(t), 14, squash) for t in cap]
    side = np.cross((0, 1, 0) if abs(up[1]) < .9 else (0, 0, 1), up)
    side /= np.linalg.norm(side)
    return grid(rings)@np.array([side, np.cross(up, side), up])+a


def human():
    """1.72 m figure facing +x, shoulders 0.44 m wide."""
    shirt, trousers, skin, hair, shoe = (230, 230, 230, 3), (82, 92, 112, 255), (224, 178, 146, 255), (38, 28, 24, 255), (70, 66, 62, 255)
    parts = [(limb((0, 0, .98), (0, 0, 1.34), .155, .175, .62), shirt), (limb((0, 0, .90), (0, 0, 1.0), .15, .15, .66), trousers),
             (limb((0, 0, 1.42), (.01, 0, 1.52), .055, .05), skin), (ball(.095, .078, .125)+(.015, 0, 1.60), skin),
             (ball(.105, .086, .10, low=-.25)+(-.002, 0, 1.645), hair), (limb((0, -.13, 1.39), (0, .13, 1.39), .075, .075), shirt)]
    for side in (-1, 1):
        parts += [(limb((0, side*.085, .88), (.01, side*.09, .48), .082, .058), trousers),
                  (limb((.01, side*.09, .48), (-.01, side*.092, .10), .058, .042), trousers),
                  (ball(.13, .046, .05, low=-.6)+(.045, side*.092, .035), shoe),
                  (limb((0, side*.195, 1.37), (-.02, side*.235, 1.10), .052, .042), shirt),
                  (limb((-.02, side*.235, 1.10), (.05, side*.225, .86), .038, .03), skin), (ball(.045, .022, .05)+(.06, side*.222, .80), skin)]
    return parts


def car(proto):
    """[(name, parent, pivot, [(triangles, colour)])]; wheels and steering are separate parts."""
    parts = {}

    def walk(node, m, part):
        kind = node['type']
        if kind == 'HingeJoint':
            solid = node['endPoint']
            name = solid.get('name', part)
            if name not in ('lb_link', 'rb_link', 'left_link', 'right_link', 'lf_link', 'rf_link'):
                walk(solid, m, part)
                return
            local = matrix(solid)
            pivot = (m@local)[:3, 3]
            parts[name] = (part, pivot, [])
            turned = np.eye(4)
            turned[:3, :3] = (m@local)[:3, :3]
            for child in solid.get('children', []):
                walk(child, turned, name)
            return
        if kind == 'Shape':
            colour = node.get('appearance', {}).get('baseColor') or (.6, .6, .6)
            colour = tuple(int(255*c**(1/2.2)) for c in colour)+(255,)
            g = node['geometry']
            shape = (box(g['size']) if g['type'] == 'Box' else cylinder(g['radius'][0], g['height'][0]) if g['type'] == 'Cylinder'
                     else ball(*g['radius']*3) if g['type'] == 'Sphere'
                     else stl(proto.parent/(g['url'] if isinstance(g['url'], str) else g['url'][0])) if g['type'] == 'Mesh' else None)
            if shape is not None:
                parts[part][2].append((shape@m[:3, :3].T+m[:3, 3], colour))
        elif kind in ('Robot', 'Solid', 'Pose', 'Transform', 'Group'):
            here = m if kind == 'Robot' else m@matrix(node)
            for child in node.get('children', []):
                walk(child, here, part)

    parts['body'] = (None, np.zeros(3), [])
    walk(parse(proto.read_text()), np.eye(4), 'body')
    return [(name, *part) for name, part in parts.items()]


def walls(quads):
    q = np.asarray(quads, float)
    return np.concatenate([q[:, [0, 1, 2]], q[:, [0, 2, 3]]])


def write(path, proto, quads, cloud):
    groups = car(proto)+[('human', None, np.zeros(3), human()), ('walls', None, np.zeros(3), [(walls(quads), (222, 219, 210, 1))])]
    vertex = np.dtype([('p', '<f4', 3), ('c', 'u1', 4)])
    blocks, header, start = [], [], 0
    for name, parent, pivot, shapes in groups:
        first = start
        for triangles, colour in shapes:
            block = np.zeros(len(triangles)*3, vertex)
            block['p'], block['c'] = triangles.reshape(-1, 3), colour
            blocks.append(block)
            start += len(block)
        header.append(dict(name=name, parent=parent, pivot=[round(float(v), 5) for v in pivot], first=first, count=start-first))
    head = json.dumps(dict(parts=header, vertices=start, points=len(cloud))).encode()
    head += b' '*(-len(head) % 4)
    path.write_bytes(len(head).to_bytes(4, 'little')+head+np.concatenate(blocks).tobytes()+cloud.astype('<f4').tobytes())
    return start//3
