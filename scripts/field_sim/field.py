"""Webots side: the physical car, its lidar, the people, and the web page. Navigation runs in the container."""
import ctypes
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
from threading import Lock, Thread
import time

from controller import Supervisor
from controller.wb import wb
import numpy as np
from PIL import Image
import yaml

HERE = Path(__file__).resolve().parent
OUT = HERE.parents[1]
CFG = json.loads((OUT/'vehicle.json').read_text())
G, AXLE_X = CFG['geometry'], CFG['axle_x']
MODEL_X, MODEL_Z, WHEEL_R, HALF_KINGPIN = .069657, .0173, .033181, .052  # model origin ahead of the rear axle
STEP, SCAN_STEPS = 32, 3
# Yaw delivered per yaw commanded: 1.19 right and .95 left in the car's log of 2026-12-23, over .92 lost to
# tire slip in this model.
RIGHT, LEFT = 1.19/.92, .95/.92
DT = STEP/1000
POINT = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('layer', '<i4'), ('time', '<f4')])
PORT, BRIDGE = int(os.environ.get('FIELD_PORT', 8790)), int(os.environ.get('FIELD_BRIDGE_PORT', 18773))


class Page:
    def __init__(self):
        cfg = yaml.safe_load((OUT/'map.yaml').read_text())
        image = Image.open(OUT/cfg['image']).convert('L')
        self.map = dict(origin=cfg['origin'][:2], resolution=cfg['resolution'], width=image.width, height=image.height)
        buffer = BytesIO()
        image.save(buffer, format='PNG')
        self.png = buffer.getvalue()
        self.lock, self.asks, self.state = Lock(), [], {}
        page = self

        class Request(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def send(self, code, data, mime='application/json'):
                self.send_response(code)
                self.send_header('Content-Type', mime)
                self.send_header('Content-Length', str(len(data)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self):
                if self.path == '/':
                    self.send(200, (HERE/'page.html').read_bytes(), 'text/html; charset=utf-8')
                elif self.path == '/map.png':
                    self.send(200, page.png, 'image/png')
                elif self.path == '/web3d.bin':
                    self.send(200, (OUT/'web3d.bin').read_bytes(), 'application/octet-stream')
                elif self.path == '/state':
                    with page.lock:
                        self.send(200, json.dumps(dict(page.state, map=page.map)).encode())
                else:
                    self.send(404, b'{}')

            def do_POST(self):
                try:
                    if self.headers.get('Origin') not in (None, f'http://127.0.0.1:{PORT}'):
                        raise ValueError('origin')
                    size = int(self.headers.get('Content-Length', 0))
                    if self.path != '/ask' or not 0 < size <= 512:
                        raise ValueError('request')
                    ask = json.loads(self.rfile.read(size))
                    if ask.get('do') not in ('arm', 'goal', 'stop', 'reset', 'place', 'person', 'clear'):
                        raise ValueError('action')
                    if ask['do'] in ('goal', 'place', 'person'):
                        if not all(type(ask.get(k)) in (int, float) and math.isfinite(ask[k]) for k in 'xy'):
                            raise ValueError('position')
                        ask['yaw'] = float(ask.get('yaw') or 0.)
                except (ValueError, AttributeError) as exc:
                    self.send(400, json.dumps(dict(error=str(exc))).encode())
                    return
                with page.lock:
                    page.asks.append(ask)
                self.send(202, b'{}')

        self.server = ThreadingHTTPServer(('127.0.0.1', PORT), Request)
        Thread(target=self.server.serve_forever, daemon=True).start()

    def take(self):
        with self.lock:
            asks, self.asks = self.asks, []
        return asks


class Car:
    def __init__(self, robot):
        self.body = robot.getSelf()
        self.rear = [robot.getDevice(n) for n in ('lb_joint', 'rb_joint')]
        self.steer = [robot.getDevice(n) for n in ('left_joint', 'right_joint')]
        for wheel in [*self.rear, *(robot.getDevice(n) for n in ('lf_point', 'rf_joint'))]:
            wheel.setPosition(float('inf'))
            wheel.setVelocity(0.)
        for name in ('lf_point', 'rf_joint'):
            robot.getDevice(name).setAvailableTorque(0.)
        self.lidar = robot.getDevice('sim_mid360')
        self.lidar.enable(STEP*SCAN_STEPS)
        self.lidar.enablePointCloud()
        self.points = self.lidar.getHorizontalResolution()*self.lidar.getNumberOfLayers()
        self.v = 0.

    def place(self, x, y, yaw):
        d = MODEL_X+AXLE_X
        self.body.getField('translation').setSFVec3f([x+d*math.cos(yaw), y+d*math.sin(yaw), MODEL_Z])
        self.body.getField('rotation').setSFRotation([0., 0., 1., yaw])
        self.body.resetPhysics()
        self.v = 0.

    def pose(self):
        p, m, u = self.body.getPosition(), self.body.getOrientation(), self.body.getVelocity()
        yaw = math.atan2(m[3], m[0])
        d = MODEL_X+AXLE_X  # base_link is `d` behind the model origin
        c, s = math.cos(yaw), math.sin(yaw)
        return (p[0]-d*c, p[1]-d*s, yaw), u[0]*c+u[1]*s, u[5]

    def drive(self, v, w):
        w *= LEFT if w*v > 0 else RIGHT
        # After a zero command the car rolled 0.05 / 0.15 / 0.26 m from 0.1 / 0.3 / 0.5 m/s (2026-12-17).
        rate = max(CFG['coast_decel'], abs(self.v)/.5) if v == 0. else .5
        self.v = max(self.v-rate*DT, min(self.v+rate*DT, v))
        yaw = w*self.v/v if v*self.v > 0. else 0.  # same curvature while the speed changes
        for i, side in enumerate((1, -1)):
            self.rear[i].setVelocity(-(self.v-side*yaw*G['track_m']/2)/WHEEL_R)
            wheel = self.v-side*yaw*HALF_KINGPIN
            if v:  # keep the wheels where they are while standing
                self.steer[i].setPosition(-side*max(-.39, min(.39, math.atan(G['wheelbase_m']*yaw/wheel) if wheel else 0.)))

    def scan(self):
        """360 one-degree bins around base_link, from returns 0.05-1.2 m high, as mid360_scan does."""
        raw = ctypes.string_at(wb.wb_lidar_get_point_cloud(self.lidar._tag), self.points*POINT.itemsize)
        data = np.frombuffer(raw, POINT)
        xyz = np.column_stack([data[k] for k in 'xyz'])
        xyz = xyz[np.isfinite(xyz).all(1)]
        flat = np.hypot(xyz[:, 0], xyz[:, 1])
        up = np.degrees(np.arctan2(xyz[:, 2], flat))
        lx, ly, lz = G['lidar_xyz_from_rear_m']
        # The lidar is mounted turned -90 degrees, as on the car.
        x, y, z = xyz[:, 1]+lx+AXLE_X, ly-xyz[:, 0], xyz[:, 2]+lz
        body = (np.abs(x) < G['length_m']/2+.03) & (np.abs(y) < G['width_m']/2+.03)
        r = np.hypot(x, y)
        keep = (up >= -7) & (up <= 52) & (z >= .05) & (z <= 1.2) & (r >= .1) & (r <= 10.) & ~body
        bins = np.round(np.degrees(np.arctan2(y[keep], x[keep]))+180).astype(int) % 360
        out = np.full(360, np.inf)
        np.minimum.at(out, bins, r[keep])
        return [round(float(v), 3) if math.isfinite(v) else None for v in out]


def main():
    robot = Supervisor()
    page, car = Page(), Car(robot)
    x, y, yaw = (float(v) for v in os.environ.get('FIELD_START', '0 0 0').split())
    car.place(x, y, yaw)
    people = [robot.getFromDef(f'PERSON_{i}') for i in range(CFG['people'])]
    seen = None  # last scan with the pose it was taken at, for the page
    placed, goal = [None]*len(people), robot.getFromDef('GOAL')
    sock = None
    for _ in range(300):
        try:
            sock = socket.create_connection(('127.0.0.1', BRIDGE), timeout=5)
            break
        except OSError:
            time.sleep(.2)
    if sock is None:
        raise RuntimeError('Navigation container is not reachable')
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    frame, contacts, trail, latest = 0, 0, [], [dict(cmd=(0., 0.))]

    def receive():  # newest answer wins, so a slow round trip never holds up the physics
        for line in sock.makefile('rb'):
            latest[0] = json.loads(line)
        latest[0] = None
    Thread(target=receive, daemon=True).start()
    log = Path(os.environ['FIELD_LOG']).open('w', buffering=1) if os.environ.get('FIELD_LOG') else None
    started, sim_started = time.monotonic(), robot.getTime()
    print(f'Field page: http://127.0.0.1:{PORT}/', flush=True)
    trial = None
    while robot.step(STEP) != -1:
        frame += 1
        asks = []
        for ask in page.take():
            if ask['do'] == 'place':
                car.place(ask['x'], ask['y'], ask['yaw'])
                trail.clear()
                contacts = 0
            elif ask['do'] == 'person':
                i = int(ask.get('n', 0)) % len(people)
                people[i].getField('translation').setSFVec3f([ask['x'], ask['y'], 0.])
                placed[i] = [ask['x'], ask['y']]
            elif ask['do'] == 'clear':
                for i, node in enumerate(people):
                    node.getField('translation').setSFVec3f([i, 0., -5.])
                    placed[i] = None
            else:
                asks.append(ask)
        pose, v, w = car.pose()
        hit = any(c.point[2] > .009 for c in car.body.getContactPoints(True))
        contacts += hit
        packet = dict(pose=pose, v=v, w=w, asks=asks)
        if frame % SCAN_STEPS == 0:
            packet['scan'] = car.scan()
            seen = dict(pose=[round(p, 3) for p in pose], ranges=packet['scan'])
        try:
            sock.sendall(json.dumps(packet).encode()+b'\n')
            reply = latest[0]
        except OSError:
            reply = None
        if reply is None:
            print('Navigation container disconnected', flush=True)
            robot.simulationQuit(1)
            return
        car.drive(*reply['cmd'])
        target = reply.get('goal')
        goal.getField('translation').setSFVec3f([*target[:2], .003] if target else [0., 0., -5.])
        if not trail or math.dist(pose[:2], trail[-1]) > .04:
            trail.append([round(p, 3) for p in pose[:2]])
        if frame == 150 and os.environ.get('FIELD_PICTURE'):
            robot.exportImage(os.environ['FIELD_PICTURE'], 90)
        state = dict(reply, pose=pose, v=v, w=w, contacts=contacts, people=placed, trail=trail[-3000:], seen=seen,
                     rate=round((robot.getTime()-sim_started)/max(time.monotonic()-started, .1), 2))
        with page.lock:
            page.state = state
        if os.environ.get('FIELD_SMOKE_RESULT'):
            # Only start the test after this instance owns the HTTP port and has bridge state.
            if trial is None and 'mode' in reply:
                trial = subprocess.Popen([sys.executable, '-B', str(HERE/'trial.py'), '--smoke'])
            if trial is not None and trial.poll() is not None:
                robot.simulationQuit(trial.returncode)
                return
        if log and frame % 3 == 0:
            log.write(json.dumps(dict(t=round(time.time(), 2), pose=[round(p, 4) for p in pose], v=round(v, 3),
                                      w=round(w, 3), cmd=reply['cmd'], contacts=contacts, reason=reply.get('reason'),
                                      guard=reply.get('guard'), mode=reply.get('mode'), goal=target,
                                      people=placed))+'\n')


if __name__ == '__main__':
    main()
