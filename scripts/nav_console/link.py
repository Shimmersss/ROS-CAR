"""Local broker for the optional, explicitly started SSH control session."""

import base64
import hashlib
import ipaddress
import json
import math
import queue
import secrets
import shlex
import subprocess
import threading
import time
from urllib.parse import urlsplit


def grid_value(grid, px, py):
    """Occupancy at a map point, or None outside the grid."""
    x, y, a = grid["origin"]
    dx, dy = px - x, py - y
    i = math.floor((dx * math.cos(a) + dy * math.sin(a)) / grid["r"])
    j = math.floor((-dx * math.sin(a) + dy * math.cos(a)) / grid["r"])
    if not (0 <= i < grid["w"] and 0 <= j < grid["h"]):
        return None
    v = base64.b64decode(grid["data"])[j * grid["w"] + i]
    return v - 256 if v > 127 else v


def check_pose(feed, q, selected):
    """An operator pose is valid only on the navigation map the car will localize in."""
    if not all(type(q.get(k)) in (int, float) and math.isfinite(q[k]) for k in ("x", "y", "yaw")) or abs(
        q["yaw"]
    ) > math.pi + 1e-6:
        raise ValueError("非法位姿")
    with feed.lock:
        s = feed.snapshot()
        if s["data"].get("/robot/state", {}).get("mapping"):
            raise ValueError("建图中不能重定位")
        live = feed.grids.get("/map")
        key = "jetson-" + hashlib.sha256(selected.encode()).hexdigest()[:16] if selected else None
        if live and s["grids"].get("/map") == live[1] == q["grid"]:
            grid = live[2]
        elif key and q["grid"] == key and s["grids"].get("/map") == "saved" and key in feed.remote:
            grid = feed.remote[key][0]
        else:
            raise ValueError("请显示车端已选导航地图")
        v = grid_value(grid, q["x"], q["y"])
        if v is None or not 0 <= v < 65:
            raise ValueError("地图外、未知或被占用的栅格")


def check_point(feed, q):
    with feed.lock:
        s = feed.snapshot()
        nav = s["data"].get("/navigation/state", {})
        entry = feed.grids.get("/map")
        if (
            not s["car"]
            or not nav.get("ready")
            or nav.get("active")
            or nav.get("fault")
            or not entry
            or s["grids"].get("/map") != q["grid"]
            or entry[1] != q["grid"]
        ):
            raise ValueError("需要实时地图、全局定位和空闲的导航器")
        for name, (stamp, _, grid) in feed.grids.items():
            if name != "/map" and time.monotonic() - stamp > 2.5:
                continue
            x, y, a = grid["origin"]
            dx, dy = q["x"] - x, q["y"] - y
            i = math.floor((dx * math.cos(a) + dy * math.sin(a)) / grid["r"])
            j = math.floor((-dx * math.sin(a) + dy * math.cos(a)) / grid["r"])
            if not (0 <= i < grid["w"] and 0 <= j < grid["h"]):
                if name == "/map":
                    raise ValueError("地图外")
                continue
            v = base64.b64decode(grid["data"])[j * grid["w"] + i]
            if (name == "/map" and v >= 65) or 99 <= v <= 100:
                raise ValueError("未知或被占用的栅格")


class Link:
    def __init__(self, url, domain, high):
        host = ipaddress.IPv4Address(urlsplit(url).hostname)
        if not host.is_private or not 0 <= domain <= 232:
            raise ValueError("需要车端内网地址及 ROS 域")
        script = (
            "cd ~/ROSCAR-current && source /opt/ros/humble/setup.bash && source install/setup.bash && "
            f"export ROS_DOMAIN_ID={domain} ROS_LOCALHOST_ONLY=0 && exec python3 -Bu scripts/nav_console/relay.py"
            + (" --high" if high else "")
        )
        self.p = subprocess.Popen(
            [
                "ssh",
                "-T",
                "-oBatchMode=yes",
                "-oStrictHostKeyChecking=yes",
                "-oConnectTimeout=5",
                "-oServerAliveInterval=2",
                "-oServerAliveCountMax=2",
                f"wheeltec@{host}",
                "bash -c " + shlex.quote(script),
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        self.lock = threading.Lock()
        self.results = {}
        self.current = {}
        self.updated = 0
        self.last = None
        threading.Thread(target=self.read, daemon=True).start()

    def read(self):
        for line in self.p.stdout:
            try:
                v = json.loads(line)
            except ValueError:
                continue
            with self.lock:
                if "ticket" in v:
                    self.current = v
                    self.updated = time.monotonic()
                elif "result" in v:
                    self.last = v
                elif v.get("ack") in self.results:
                    self.results[v["ack"]].put(v)

    def status(self):
        with self.lock:
            if self.p.poll() is not None or time.monotonic() - self.updated > 0.18:
                return {}
            return dict(self.current, last=self.last)

    def send(self, q):
        rid = q["id"] = secrets.token_hex(12)
        if not isinstance(q["client"], str) or not 8 <= len(q["client"]) <= 64:
            raise ValueError("无效页面")
        line = json.dumps(q, allow_nan=False) + "\n"
        wait = queue.Queue()
        with self.lock:
            if len(self.results) > 8 and q["action"] not in ("estop", "stop"):
                raise ValueError("通道忙")
            self.results[rid] = wait
            try:
                self.p.stdin.write(line)
            except OSError:
                self.results.pop(rid, None)
                raise
        try:
            return wait.get(timeout=0.7)
        except queue.Empty:
            return dict(ok=False, detail="回执超时，请核对车端状态")
        finally:
            with self.lock:
                self.results.pop(rid, None)
