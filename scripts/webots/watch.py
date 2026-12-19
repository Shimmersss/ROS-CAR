"""Local read-only live view independent of Webots restarts."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import time

ROOT = Path(__file__).resolve().parents[2] / 'artifacts/webots-roscar'
PORT = 18770


def newest():
    candidates = ROOT.glob('????????-??????-??????/display.jsonl')
    return max((p for p in candidates if not p.is_symlink() and p.stat().st_size),
               key=lambda p: p.stat().st_mtime, default=None)


def frames(path, history=False):
    with path.open('rb') as stream:
        # Include the previous complete frame if Webots is midway through a write.
        stream.seek(max(0, path.stat().st_size - (12000000 if history else 256000)))
        if stream.tell():
            stream.readline()
        lines = stream.read().split(b'\n')[:-1]
    if not lines:
        return b'[]' if history else b'{}'
    if history:
        return b'[' + b','.join(lines[-2400:]) + b']'
    return lines[-1]


class View(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.headers.get('Host') != f'127.0.0.1:{PORT}':
            return self.send_error(403)
        mime = 'application/json'
        if self.path == '/live':
            data = self.server.page
            mime = 'text/html'
        elif self.path == '/identity':
            data = b'"roscar-webots-watch-v1"'
        elif self.path in ('/history', '/display'):
            source = self.server.latest
            if not source:
                data = b'[]' if self.path == '/history' else b'{}'
            else:
                data = frames(source, self.path == '/history')
        else:
            return self.send_error(404)
        self.send_response(200)
        self.send_header('Content-Type', mime + '; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)


if __name__ == '__main__':
    from archive_live import page
    with ThreadingHTTPServer(('127.0.0.1', PORT), View) as server:
        server.page = page().encode()
        server.timeout = .2
        server.latest = None
        updated = checked = 0.
        deadline = time.monotonic() + 180
        while time.monotonic() < deadline:
            if time.monotonic() >= checked:
                server.latest = newest()
                checked = time.monotonic() + .25
                if server.latest and server.latest.stat().st_mtime != updated:
                    updated = server.latest.stat().st_mtime
                    deadline = time.monotonic() + 180
            server.handle_request()
