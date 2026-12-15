#!/usr/bin/env python3
"""Paint a saved grid map in the browser (this computer only, standard library only).

    python3 scripts/edit_map.py                # newest map in data/maps
    python3 scripts/edit_map.py data/maps/map_20261211_181052.yaml

The original is never changed: saving writes <map>_edited.pgm/.yaml (plus a copy of its .pcd).
"""
import argparse
import base64
import json
import os
import re
import shutil
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

ROOT = Path(__file__).resolve().parent.parent
PAGE = Path(__file__).with_name('edit_map.html')
EDITED = re.compile(r'_edited\d*$')
# map_server reads gray 205 as 0.19608; map_saver's free_thresh 0.25 would make unknown free.
FREE_THRESH = '0.196'
CELLS = {0, 205, 254}  # occupied, unknown, free in map_saver's trinary images


def read_pgm(blob):
    """(width, height, pixels) of a binary 8-bit PGM; comments in the header are allowed."""
    match = re.match(rb'P5(?:\s+|#[^\n]*\n)+(\d+)(?:\s+|#[^\n]*\n)+(\d+)(?:\s+|#[^\n]*\n)+255\s', blob)
    if not match:
        raise ValueError('Not an 8-bit binary PGM')
    width, height = int(match[1]), int(match[2])
    pixels = blob[match.end():]
    if not width or not height or len(pixels) != width*height:
        raise ValueError('PGM size does not match its header')
    return width, height, pixels


class Maps:
    def __init__(self, folder):
        self.folder = Path(folder).resolve()

    def names(self):
        """Map names (yaml stems), newest first."""
        found = sorted(self.folder.glob('*.yaml'), key=lambda p: p.stat().st_mtime, reverse=True)
        return [p.stem for p in found if p.with_suffix('.pgm').is_file()]

    def load(self, name):
        if name not in self.names():
            raise ValueError('No such map: %s' % name)
        text = (self.folder/(name+'.yaml')).read_text(encoding='utf-8')
        width, height, pixels = read_pgm((self.folder/(name+'.pgm')).read_bytes())
        resolution = float(re.search(r'^resolution:\s*(\S+)', text, re.M)[1])
        origin = [float(v) for v in re.search(r'^origin:\s*\[([^\]]+)\]', text, re.M)[1].split(',')]
        return dict(name=name, width=width, height=height, resolution=resolution, origin=origin,
                    edited=bool(EDITED.search(name)), pixels=pixels, yaml=text)

    def save(self, name, pixels):
        """Save edits; an original goes to a new _edited name, an edited map is updated in place."""
        source = self.load(name)
        if len(pixels) != source['width']*source['height']:
            raise ValueError('Map size changed')
        if not set(pixels) <= CELLS | set(source['pixels']):
            raise ValueError('Unexpected cell values')
        target = name
        if not source['edited']:
            number = 1
            while True:
                target = name+'_edited'+(str(number) if number > 1 else '')
                if not any((self.folder/(target+s)).exists() for s in ('.yaml', '.pgm', '.pcd')):
                    break
                number += 1
        yaml = re.sub(r'^image:.*$', lambda _: 'image: %s.pgm' % target, source['yaml'], count=1, flags=re.M)
        yaml, found = re.subn(r'^free_thresh:.*$', 'free_thresh: '+FREE_THRESH, yaml, flags=re.M)
        if not found:
            yaml = yaml.rstrip('\n')+'\nfree_thresh: '+FREE_THRESH+'\n'
        header = b'P5\n%d %d\n255\n' % (source['width'], source['height'])
        self.write(target+'.pgm', header+pixels)
        cloud = self.folder/(name+'.pcd')
        if target != name and cloud.is_file():
            shutil.copy2(cloud, self.folder/(target+'.pcd'))
        self.write(target+'.yaml', yaml.encode('utf-8'))  # last: the map is listed once complete
        return target

    def write(self, filename, blob):
        tmp = self.folder/('.'+filename+'.tmp')
        tmp.write_bytes(blob)
        os.replace(tmp, self.folder/filename)


def handler(maps, first):
    class Handler(BaseHTTPRequestHandler):
        def local(self):
            # Other web pages must not reach this server, also not through a rebound DNS name.
            host = (self.headers.get('Host') or '').rsplit(':', 1)[0]
            return host in ('127.0.0.1', 'localhost')

        def reply(self, code, body, kind='application/json; charset=utf-8'):
            if not isinstance(body, bytes):
                body = json.dumps(body, ensure_ascii=False).encode('utf-8')
            self.send_response(code)
            for key, value in (('Content-Type', kind), ('Content-Length', str(len(body))),
                               ('Cache-Control', 'no-store')):
                self.send_header(key, value)
            self.end_headers()
            self.wfile.write(body)

        def handle_request(self, method):
            url = urlparse(self.path)
            name = parse_qs(url.query).get('name', [''])[0]
            if not self.local():
                return self.reply(403, dict(error='local only'))
            try:
                if method == 'GET' and url.path == '/':
                    return self.reply(200, PAGE.read_bytes(), 'text/html; charset=utf-8')
                if method == 'GET' and url.path == '/api/maps':
                    return self.reply(200, dict(names=maps.names(), first=first))
                if method == 'GET' and url.path == '/api/map':
                    data = maps.load(name)
                    data['pixels'] = base64.b64encode(data['pixels']).decode('ascii')
                    data.pop('yaml')
                    return self.reply(200, data)
                if method == 'POST' and url.path == '/api/save':
                    if self.headers.get('X-Map-Editor') != '1':  # cross-site pages cannot set this
                        return self.reply(403, dict(error='missing header'))
                    length = int(self.headers.get('Content-Length') or 0)
                    if not 0 < length <= 64*1024*1024:
                        raise ValueError('Bad request size')
                    target = maps.save(name, self.rfile.read(length))
                    print('saved', maps.folder/(target+'.pgm'), flush=True)
                    return self.reply(200, dict(name=target, folder=str(maps.folder)))
                self.reply(404, dict(error='not found'))
            except (ValueError, OSError, TypeError) as exc:
                self.reply(400, dict(error=str(exc)))

        def do_GET(self):
            self.handle_request('GET')

        def do_POST(self):
            self.handle_request('POST')

        def log_message(self, *args):
            pass
    return Handler


def main():
    parser = argparse.ArgumentParser(description='Paint a saved grid map in the browser.')
    parser.add_argument('map', nargs='?', default=str(ROOT/'data/maps'), help='map .yaml/.pgm, or a folder of maps')
    parser.add_argument('--port', type=int, default=8791)
    parser.add_argument('--no-browser', action='store_true')
    args = parser.parse_args()
    path = Path(args.map)
    maps = Maps(path if path.is_dir() else path.parent)
    names = maps.names()
    first = names[0] if path.is_dir() and names else path.stem
    if first not in names:
        raise SystemExit('No map found: %s' % path)
    try:
        server = ThreadingHTTPServer(('127.0.0.1', args.port), handler(maps, first))
    except OSError:  # port taken
        server = ThreadingHTTPServer(('127.0.0.1', 0), handler(maps, first))
    url = 'http://127.0.0.1:%d/' % server.server_port
    print('Map editor: %s  (Ctrl+C to quit)' % url, flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
