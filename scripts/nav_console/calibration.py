"""Local-only calibration console. No velocity publishers, mode changes or ROS replay."""

import argparse
import ipaddress
import json
import re
import secrets
import shlex
import subprocess
import sys
import threading
import time
import urllib.request
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
STORE = ROOT / "artifacts/navigation-calibration"
NAME = re.compile(r"nav-cal-\d{8}-\d{6}(?:-[a-f0-9]{6})?")
OPTIONS = ["-oBatchMode=yes", "-oStrictHostKeyChecking=yes", "-oConnectTimeout=5"]
LIMIT = 600


def analyze(folder):
    bag = folder / "bag"
    meta = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    for name in meta["relative_file_paths"]:
        if Path(name).name != name or not name.endswith(".db3") or not (bag / name).is_file():
            raise ValueError("录包文件不完整")
    if not meta.get("message_count"):
        raise ValueError("empty")
    out = folder / "report"
    if not out.exists():
        temp = folder / ("analysis-" + secrets.token_hex(4))
        subprocess.run(
            [
                sys.executable,
                "-B",
                str(ROOT / "scripts/calibrate_navigation.py"),
                str(bag),
                "--out",
                str(temp),
            ],
            check=True,
            timeout=240,
        )
        temp.rename(out)
    return json.loads((out / "report.json").read_text())


def summary(folder):
    d = json.loads((folder / "report/report.json").read_text())
    meta = yaml.safe_load((folder / "bag/metadata.yaml").read_text())["rosbag2_bagfile_information"]
    return dict(
        name=folder.name,
        duration=round(meta["duration"]["nanoseconds"] / 1e9, 1),
        counts=d["counts"],
        peak=d.get("peak_wheel_mps"),
        synthetic=d.get("synthetic", False),
        stops=d["stops"],
        arcs=d["arcs"],
    )


class Recorder:
    def __init__(self, host, domain, store=STORE):
        ip = ipaddress.IPv4Address(host)
        if not ip.is_private or not 0 <= domain <= 232:
            raise ValueError("内网地址或 ROS 域无效")
        self.target = "wheeltec@" + str(ip)
        self.domain = domain
        self.store = store
        store.mkdir(parents=True, exist_ok=True)
        self.marker = store / "pending.json"
        self.lock = threading.RLock()
        self.name = None
        self.started = None
        self.phase = "idle"
        self.detail = ""
        if self.marker.exists():
            pending = json.loads(self.marker.read_text())
            if not NAME.fullmatch(pending["name"]) or pending["target"] != self.target:
                raise ValueError("请检查上次采集主机")
            self.name = pending["name"]
            self.started = pending["started"]
            self.phase = "recover"
            self.detail = "上次采集尚未完成，请结束并取回数据。"

    def ssh(self, cmd):
        return subprocess.check_output(
            ["ssh", *OPTIONS, self.target, "bash -c " + shlex.quote("set -e; " + cmd)], timeout=32, text=True
        ).strip()

    def state(self):
        with self.lock:
            return dict(
                phase=self.phase,
                name=self.name,
                detail=self.detail,
                elapsed=max(0, int(time.time() - self.started)) if self.started else 0,
                limit=LIMIT,
            )

    def action(self, action, expected):
        with self.lock:
            if expected != self.name:
                raise ValueError("页面状态已变化，请刷新")
            if action == "start" and self.phase in ("idle", "done", "error"):
                self.name = time.strftime("nav-cal-%Y%m%d-%H%M%S-") + secrets.token_hex(3)
                self.phase = "starting"
            elif action == "finish" and self.phase in ("recording", "recover"):
                self.phase = "finishing"
            else:
                raise ValueError("任务状态已变化")
            self.detail = ""
            threading.Thread(target=self.work, args=(action,), daemon=True).start()

    def work(self, action):
        name = self.name
        unit = "roscar-" + name + ".service"
        bag = '"$HOME/' + name + '"'
        try:
            if action == "start":
                self.ssh(
                    'test "$(df -Pk "$HOME" | tail -1 | awk \'{print $4}\')" -gt 1048576; '
                    'if pgrep -f "^/[^ ]*python[^ ]* [^ ]*/ros2 bag record" >/dev/null; then exit 7; fi'
                )
                script = (ROOT / "scripts/record_navigation_calibration.sh").read_text()
                command = (
                    "set -e; cd ~/ROSCAR-current; source /opt/ros/humble/setup.bash; source install/setup.bash; "
                    f"export ROS_DOMAIN_ID={self.domain} ROS_LOCALHOST_ONLY=0; set -- {bag};\n" + script
                )
                self.started = time.time()
                self.marker.write_text(json.dumps(dict(name=name, target=self.target, started=self.started)))
                self.ssh(
                    f"systemd-run --user --quiet --collect --unit={unit} -p KillSignal=SIGINT "
                    f"-p TimeoutStopSec=20 -p RuntimeMaxSec={LIMIT} /bin/bash -c "
                    + shlex.quote(command)
                    + f'; for i in {{1..40}}; do if compgen -G "$HOME/{name}/*.db3" >/dev/null && systemctl --user is-active --quiet {unit}; then exit 0; fi; sleep .25; done; exit 8'
                )
                with self.lock:
                    self.phase = "recording"
                timer = threading.Timer(
                    max(1, LIMIT + 2 - (time.time() - self.started)), self.auto, args=(name,)
                )
                timer.daemon = True
                timer.start()
                threading.Thread(target=self.watch, args=(name, unit), daemon=True).start()
                return
            self.ssh(
                f"if systemctl --user is-active --quiet {unit}; then systemctl --user stop {unit}; fi; "
                f"for i in {{1..40}}; do if test -s {bag}/metadata.yaml; then exit 0; fi; sleep .25; done; "
                f"if ! test -d {bag} && ! systemctl --user is-active --quiet {unit}; then exit 9; fi; exit 10"
            )
            self.phase = "copying"
            folder = self.store / name
            (folder / "bag").mkdir(parents=True, exist_ok=True)
            subprocess.run(
                [
                    "rsync",
                    "-rt",
                    "--checksum",
                    "-e",
                    "ssh " + " ".join(OPTIONS),
                    self.target + ":" + name + "/",
                    str(folder / "bag") + "/",
                ],
                check=True,
                timeout=240,
            )
            self.phase = "analyzing"
            analyze(folder)
            with self.lock:
                self.marker.unlink(missing_ok=True)
                self.phase = "done"
                self.started = None
        except Exception as e:
            print(name, self.phase, type(e).__name__, getattr(e, "returncode", ""), flush=True)
            with self.lock:
                if (
                    isinstance(e, subprocess.CalledProcessError)
                    and e.returncode == 9
                    and self.phase == "finishing"
                ):
                    self.marker.unlink(missing_ok=True)
                self.detail = {
                    "starting": "未确认录制，请检查连接、剩余空间或其他录包进程。",
                    "finishing": "未取到完整录包，请检查车端连接。",
                    "copying": "传输中断，车端文件已保留。",
                    "analyzing": "分析失败，原始录包已保留。",
                }.get(self.phase, "操作失败")
                if self.phase == "analyzing":
                    if str(e) == "empty":
                        self.detail = "没有采到数据，请检查车辆连接后重新开始。"
                    self.marker.unlink(missing_ok=True)
                self.phase = "recover" if self.marker.exists() else "error"
                if self.phase == "error":
                    self.started = None

    def watch(self, name, unit):
        while True:
            time.sleep(6)
            if self.phase != "recording" or self.name != name:
                return
            try:
                size = self.ssh(
                    f'if systemctl --user is-active --quiet {unit}; then du -sk "$HOME/{name}" | cut -f1; else echo closed; fi'
                )
                if size == "closed":
                    self.auto(name)
                    return
                detail = f"车端录制中 · 已写入 {int(size) / 1024:.1f} MiB。关闭页面不会停止录制。"
            except (OSError, subprocess.SubprocessError, ValueError):
                detail = "暂时无法核对车端录制状态，恢复连接后可结束并取回。"
            with self.lock:
                if self.phase == "recording" and self.name == name:
                    self.detail = detail

    def auto(self, name):
        with self.lock:
            if self.phase == "recording" and self.name == name:
                self.action("finish", name)


class Page(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def allowed(self):
        return self.headers.get("Host") == f"127.0.0.1:{self.server.server_port}"

    def reply(self, v, mime="application/json"):
        body = v if isinstance(v, bytes) else json.dumps(v, allow_nan=False).encode()
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'",
        )
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        if (
            not self.allowed()
            or self.path != "/record"
            or self.headers.get("Origin") != "http://" + self.headers["Host"]
            or self.headers.get("X-Calibration") != "1"
            or self.headers.get("Content-Type") != "application/json"
        ):
            return self.send_error(403)
        try:
            size = int(self.headers["Content-Length"])
            if not 0 < size < 256:
                raise ValueError()
            q = json.loads(self.rfile.read(size))
            self.server.rec.action(q["action"], q["name"])
            self.reply(dict(ok=True))
        except (KeyError, ValueError, TypeError):
            self.send_error(409)

    def do_GET(self):
        if (
            not self.allowed()
            or self.headers.get("Sec-Fetch-Site") == "cross-site"
            and self.headers.get("Sec-Fetch-Mode") != "navigate"
        ):
            return self.send_error(403)
        rec = self.server.rec
        if self.path in ("/", "/calibration.js"):
            page = self.path == "/"
            return self.reply(
                (HERE / ("calibration.html" if page else "calibration.js")).read_bytes(),
                "text/html;charset=utf-8" if page else "text/javascript;charset=utf-8",
            )
        if self.path == "/live":
            try:
                with urllib.request.urlopen("http://127.0.0.1:8787/state", timeout=0.7) as resp:
                    d = json.load(resp)
                data = d["data"] if d["connected"] else {}
                return self.reply(
                    dict(
                        speed=data.get("/odom", [None])[0],
                        auth=data.get("/control/state", {}).get("authority_state"),
                        lio=data.get("/navigation/lio_state", {}).get("ok"),
                        scan=bool(data.get("/scan") or d.get("relativeScan")),
                    )
                )
            except (OSError, KeyError, ValueError):
                return self.reply({})
        if self.path == "/status":
            return self.reply(rec.state())
        if self.path == "/history":
            return self.reply(
                sorted(
                    [
                        f.name
                        for f in rec.store.iterdir()
                        if NAME.fullmatch(f.name) and (f / "report/report.json").exists()
                    ],
                    reverse=True,
                )
            )
        parts = self.path.split("/")
        if len(parts) == 3 and NAME.fullmatch(parts[1]):
            folder = rec.store / parts[1]
            if (folder / "report/report.json").exists():
                if parts[2] == "summary":
                    return self.reply(summary(folder))
                if parts[2] in ("trajectory.png", "README.md", "report.json"):
                    return self.reply(
                        (folder / "report" / parts[2]).read_bytes(),
                        {
                            "trajectory.png": "image/png",
                            "README.md": "text/plain;charset=utf-8",
                            "report.json": "application/json",
                        }[parts[2]],
                    )
        self.send_error(404)


def start_local(host, domain):
    try:
        server = ThreadingHTTPServer(("127.0.0.1", 8788), Page)
    except OSError:
        return
    server.rec = Recorder(host, domain)
    threading.Thread(target=server.serve_forever, daemon=True).start()


def main():
    a = argparse.ArgumentParser()
    a.add_argument("--host", default="192.168.2.172")
    a.add_argument("--domain", type=int, default=182)
    a.add_argument("--open", action="store_true")
    args = a.parse_args()
    url = "http://127.0.0.1:8788/"
    try:
        server = ThreadingHTTPServer(("127.0.0.1", 8788), Page)
    except OSError:
        if not args.open:
            raise
        with urllib.request.urlopen(url + "status", timeout=2) as response:
            assert "phase" in json.load(response)
        webbrowser.open(url)
        return
    server.rec = Recorder(args.host, args.domain)
    if args.open:
        webbrowser.open(url)
    print(url, flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
