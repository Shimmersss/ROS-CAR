"""Serve the Webots map and pass local controls to its simulation thread."""
from functools import partial
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
import json
import math
import os
from pathlib import Path
from threading import Lock, Thread
import time

from PIL import Image
import yaml


class MiniMap:
    def __init__(self, map_path):
        config = yaml.safe_load(map_path.read_text())
        with Image.open(map_path.parent / config['image']) as source:
            self.grid = source.convert('L')
        self.resolution = float(config['resolution'])
        self.free_thresh = float(config['free_thresh'])
        if config['origin'][2] != 0. or config['negate'] != 0:
            raise ValueError('The mini-map requires an axis-aligned, non-inverted raster')
        self.origin = config['origin'][:2]
        self.map_size = [dimension * self.resolution for dimension in self.grid.size]
        title = 'ROSCAR · 走廊仿真'
        self.title = title
        occupied_thresh = float(config['occupied_thresh'])
        palette = [rgb for shade in range(256) for rgb in (
            (52, 67, 80) if 1. - shade / 255. > occupied_thresh else
            (238, 244, 242) if 1. - shade / 255. < self.free_thresh else (177, 188, 196))]
        recolored = self.grid.convert('P')
        recolored.putpalette(palette)
        image = BytesIO()
        recolored.save(image, format='PNG')
        self.png = image.getvalue()
        self.page = Path(__file__).with_name('minimap.html').read_text().replace('Webots 小地图', title).encode()
        self.lock = Lock()
        self.goal = None
        self.cancel = False
        self.reserved = False
        self.last_update = None
        self.result = None
        self.trail = []
        self.snapshot = {'pose': None, 'target': None, 'state': 0, 'status': '', 'ready': False}

    def start(self):
        port = int(os.environ.get('WEBOTS_MINIMAP_PORT', '0'))
        self.server = ThreadingHTTPServer(('127.0.0.1', port), partial(MapRequest, self))
        self.port = self.server.server_port
        Thread(target=self.server.serve_forever, daemon=True).start()
        print(f'Webots small map: http://127.0.0.1:{self.port}/', flush=True)

    def close(self):
        self.server.shutdown()
        self.server.server_close()

    def state(self):
        with self.lock:
            live = self.last_update is not None and time.monotonic() - self.last_update < 2.
            return {**self.snapshot, 'mapSize': self.map_size, 'mapOrigin': self.origin,
                    'result': self.result, 'trail': list(self.trail), 'live': live,
                    'ready': self.snapshot['ready'] and live and not self.reserved,
                    'pending': self.reserved}

    def send_goal(self, goal):
        x, y = (value - origin for value, origin in zip(goal, self.origin))
        width, height = self.map_size
        if not (0 <= x < width and 0 <= y < height):
            return '请选择地图内的空地'
        col = int(x / self.resolution)
        row = self.grid.height - 1 - int(y / self.resolution)
        if 1. - self.grid.getpixel((col, row)) / 255. >= self.free_thresh:
            return '选点在墙上或未知区域'
        with self.lock:
            if (self.last_update is None or time.monotonic() - self.last_update >= 2.
                    or not self.snapshot['ready'] or self.reserved):
                return '小车还没准备好，请等状态显示可以选点'
            self.goal = goal
            self.reserved = True
            self.result = None
            self.trail.clear()
        return None

    def stop(self):
        with self.lock:
            self.goal = None
            self.cancel = True
            self.reserved = True

    def take_command(self):
        with self.lock:
            command = self.goal, self.cancel
            self.goal = None
            self.cancel = False
            return command

    def update(self, pose, target, state, status, ready, handled):
        with self.lock:
            self.snapshot = dict(pose=pose, target=target, state=state, status=status, ready=ready)
            if state == -1 and pose is not None and (not self.trail or math.dist(pose[:2], self.trail[-1]) > .045):
                self.trail.append(pose[:2])
            self.last_update = time.monotonic()
            if handled and self.goal is None and not self.cancel:
                self.reserved = False

    def park_result(self, summary):
        with self.lock:
            self.result = {key: summary[key] for key in ('status', 'error_m', 'wall_contact_samples',
                                                        'final_second_max_speed_mps')}


class MapRequest(BaseHTTPRequestHandler):
    def __init__(self, panel, *args, **kwargs):
        self.panel = panel
        super().__init__(*args, **kwargs)

    def log_message(self, *args):
        pass

    def send_data(self, code, data, mime):
        self.send_response(code)
        self.send_header('Content-Type', mime)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def send_json(self, code, data):
        self.send_data(code, json.dumps(data, ensure_ascii=False).encode(), 'application/json; charset=utf-8')

    def do_GET(self):
        if self.path == '/live':
            self.send_data(200, Path(__file__).with_name('live.html').read_bytes(), 'text/html; charset=utf-8')
        elif self.path == '/display':
            with self.panel.lock:
                data = dict(getattr(self.panel, 'display', {}))
            self.send_json(200, data)
        elif self.path == '/':
            self.send_data(200, self.panel.page, 'text/html; charset=utf-8')
        elif self.path == '/map.png':
            self.send_data(200, self.panel.png, 'image/png')
        elif self.path == '/state':
            self.send_json(200, self.panel.state())
        else:
            self.send_error(404)

    def do_POST(self):
        if self.headers.get('Origin') != f'http://127.0.0.1:{self.panel.port}':
            self.send_json(403, {'error': '请从本机小地图发送指令'})
            return
        if self.path == '/stop':
            self.panel.stop()
            self.send_json(202, {})
            return
        if self.path != '/goal':
            self.send_error(404)
            return
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if not 0 < length <= 256:
                raise ValueError()
            goal = json.loads(self.rfile.read(length))
            if not isinstance(goal, list) or len(goal) != 2 or not all(
                    type(value) in (int, float) and math.isfinite(value) for value in goal):
                raise ValueError()
        except (ValueError, OverflowError):
            self.send_json(400, {'error': '目标坐标无效'})
            return
        error = self.panel.send_goal(goal)
        self.send_json(409 if error else 202, {'error': error} if error else {})
