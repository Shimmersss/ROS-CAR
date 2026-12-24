"""Loopback console. Foxglove remains subscription-only. SSH control requires explicit opt-in."""

import argparse
import base64
import hashlib
import io
import json
import math
import struct
import subprocess
import threading
import time
import zipfile
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlsplit

import numpy as np
import websocket
import yaml
from PIL import Image
from rosbags.typesys import Stores, get_typestore

HERE = Path(__file__).resolve().parent
DEFAULT_MAP = HERE.parents[1] / "data/maps/map_20261211_181052_final.yaml"
TYPES = get_typestore(Stores.ROS2_HUMBLE)
TOPICS = {
    "/robot/state": "std_msgs/msg/String",
    "/control/state": "std_msgs/msg/String",
    "/navigation/speed_gear": "std_msgs/msg/String",
    "/received_global_plan": "nav_msgs/msg/Path",
    "/navigation/state": "std_msgs/msg/String",
    "/navigation/lio_state": "std_msgs/msg/String",
    "/PowerVoltage": "std_msgs/msg/Float32",
    "/cmd_vel": "geometry_msgs/msg/Twist",
    "/navigation/cmd_vel_raw": "geometry_msgs/msg/Twist",
    "/odom": "nav_msgs/msg/Odometry",
    "/tf": "tf2_msgs/msg/TFMessage",
    "/tf_static": "tf2_msgs/msg/TFMessage",
    "/map": "nav_msgs/msg/OccupancyGrid",
    "/mapping/merged_map": "nav_msgs/msg/OccupancyGrid",
    "/local_costmap/costmap": "nav_msgs/msg/OccupancyGrid",
    "/global_costmap/costmap": "nav_msgs/msg/OccupancyGrid",
    "/scan": "sensor_msgs/msg/LaserScan",
    "/navigation/active_goal": "geometry_msgs/msg/PoseStamped",
    "/plan": "nav_msgs/msg/Path",
    "/local_plan": "nav_msgs/msg/Path",
    "/transformed_global_plan": "nav_msgs/msg/Path",
    "/lookahead_collision_arc": "nav_msgs/msg/Path",
}


TF_FRESH_S = 1.2


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    x, y, theta = a
    u, v, phi = b
    return (
        x + math.cos(theta) * u - math.sin(theta) * v,
        y + math.sin(theta) * u + math.cos(theta) * v,
        theta + phi,
    )


def pose(p):
    return p.position.x, p.position.y, yaw(p.orientation)


def grid(width, height, resolution, origin, data, source):
    if (
        not all(math.isfinite(v) for v in origin)
        or width * height != data.size
        or not width * height
        or not 0 < resolution < 10
    ):
        raise ValueError("Invalid grid")
    return dict(
        w=width,
        h=height,
        r=resolution,
        origin=origin,
        source=source,
        data=base64.b64encode(data.tobytes()).decode(),
    )


def saved_map(path):
    c = yaml.safe_load(path.read_text())
    return decode_map(c, (path.parent / c["image"]).read_bytes(), path.stem)


def decode_map(c, raw, name):
    with Image.open(io.BytesIO(raw)) as image:
        if image.width * image.height > 16000000:
            raise ValueError("地图过大")
        gray = np.flipud(np.asarray(image.convert("L"))) / 255
    prob = gray if c["negate"] else 1 - gray
    cells = np.where(prob > c["occupied_thresh"], 100, np.where(prob < c["free_thresh"], 0, -1))
    return grid(image.width, image.height, c["resolution"], c["origin"], cells.astype("int8"), name)


class Feed:
    def __init__(self, url, path):
        self.url = url
        self.saved = saved_map(path) if path.exists() else None
        self.library = {}
        for file in sorted(path.parent.glob("*.yaml"), reverse=True):
            try:
                cfg = yaml.safe_load(file.read_text())
                image = (file.parent / cfg["image"]).resolve()
                if (
                    image.parent != file.parent.resolve()
                    or image.suffix.lower() not in (".pgm", ".png")
                    or file.is_symlink()
                ):
                    continue
                g = saved_map(file)
                cfg["image"] = image.name
                self.library[file.stem] = (g, cfg, image.read_bytes(), file.with_suffix(".pcd").is_file())
            except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError):
                continue
        self.remote = {}
        self.catalog_lock = threading.Lock()
        self.lock = threading.RLock()
        self.last_view = -100
        self.sequence = time.time_ns()
        self.reset()

    def reset(self):
        with self.lock:
            self.connected = False
            self.last_rx = None
            self.values = {}
            self.edges = {}
            self.grids = {}
            self.trail = deque(maxlen=1200)
            self.relative_trail = deque(maxlen=1200)
            self.bad = set()
            self.scan_frame = None

    def tf_limit(self, now):
        """Longest transform age to draw with.

        The car calls itself ready only while its own map pose is under 0.5 s old. /tf can reach this
        page seconds late on a busy Jetson, so a ready car keeps its last position instead of blinking.
        """
        stamp, nav = self.values.get("/navigation/state", (-100, {}))
        return 6.0 if nav.get("ready") is True and now - stamp < 1.5 else TF_FRESH_S

    def car_delay(self, now):
        ages = [now - self.edges[k][2] for k in ("base_footprint", "odom")
                if k in self.edges and self.edges[k][2] is not None]
        return max(ages, default=0)

    def transform(self, frame, now, target="map"):
        result = (0, 0, 0)
        seen = set()
        while frame != target:
            # MID360 mapping launches an identity map -> odom. Foxglove may
            # have subscribed to /tf_static before the transient publishers.
            stamp, robot = self.values.get("/robot/state", (-100, {}))
            if (frame == "odom" and target == "map" and robot.get("mapping") is True
                    and robot.get("module") == "NAVIGATION" and 0 <= now-stamp < 1.5):
                return result
            if frame in seen or frame not in self.edges:
                return None
            seen.add(frame)
            parent, offset, stamp = self.edges[frame]
            if stamp is not None and now - stamp > self.tf_limit(now):
                return None
            result = compose(offset, result)
            frame = parent
        return result

    def put(self, topic, m, now):
        if topic in ("/tf", "/tf_static"):
            for tf in m.transforms:
                tr = tf.transform
                xyz = tr.translation
                offset = (xyz.x, xyz.y, yaw(tr.rotation))
                if not all(math.isfinite(n) for n in offset):
                    self.edges.pop(tf.child_frame_id, None)
                    continue
                self.edges[tf.child_frame_id] = (tf.header.frame_id, offset, now if topic == "/tf" else None)
            return
        if topic.endswith("state") or topic == "/navigation/speed_gear":
            value = json.loads(m.data)
            if not isinstance(value, dict):
                raise ValueError("Invalid state")
            if topic == "/robot/state":
                prev = self.values.get(topic, (0, {}))[1]
                if prev.get("phase") == "RELOCALIZING" != value.get("phase"):
                    # Never show the position from before the relocalization as its result.
                    self.edges = {k: e for k, e in self.edges.items() if e[2] is None}
                # The saved navigation map is latched and sent once. Authorizing or stopping bumps
                # the generation but keeps the module, so its map stays valid.
                kept = (
                    self.grids.get("/map")
                    if prev.get("module") == value.get("module") == "NAVIGATION"
                    and not prev.get("mapping")
                    and not value.get("mapping")
                    else None
                )
                if prev.get("module") != value.get("module"):
                    self.grids.pop("/map", None)
                if prev.get("generation") != value.get("generation") or prev.get("mapping") != value.get(
                    "mapping"
                ):
                    self.trail.clear()
                    self.relative_trail.clear()
                    self.grids.clear()
                    if kept:
                        self.grids["/map"] = kept
                    if prev.get("mapping") != value.get("mapping"):
                        self.edges.pop("odom", None)
                    self.edges = {k: v for k, v in self.edges.items() if v[2] is None}
                    for k in list(self.values):
                        if k.startswith("/navigation/") or TOPICS[k] in (
                            "nav_msgs/msg/Path",
                            "sensor_msgs/msg/LaserScan",
                        ):
                            del self.values[k]
            previous = self.values.get(topic, (0, {}))[1]
            if topic == "/navigation/state" and (
                not value.get("active")
                or (value.get("reason") == "goal_received" and previous.get("reason") != "goal_received")
            ):
                for k in list(self.values):
                    if TOPICS[k] == "nav_msgs/msg/Path" or k == "/navigation/active_goal":
                        del self.values[k]
        elif topic == "/PowerVoltage":
            value = m.data
        elif topic == "/odom" or topic.endswith(("cmd_vel", "cmd_vel_raw")):
            v = m.twist.twist if topic == "/odom" else m
            value = [v.linear.x, v.angular.z]
        else:
            transform = self.transform(m.header.frame_id, now)
            if topic == "/scan":
                self.scan_frame = "map"
                if transform is None:
                    transform = self.transform(m.header.frame_id, now, "odom")
                    self.scan_frame = "odom"
                self.values.pop(topic, None)
            if transform is None:
                return
            if topic in ("/map", "/mapping/merged_map") or topic.endswith("/costmap"):
                meta = m.info
                self.sequence += 1
                self.grids[topic] = (
                    now,
                    str(self.sequence),
                    grid(
                        meta.width,
                        meta.height,
                        meta.resolution,
                        compose(transform, pose(meta.origin)),
                        m.data,
                        topic,
                    ),
                )
                self.values.pop(topic, None)
                return
            if topic == "/scan":
                r = np.asarray(m.ranges)
                a = m.angle_min + np.arange(len(r)) * m.angle_increment + transform[2]
                valid = np.isfinite(r) & (r >= m.range_min) & (r <= m.range_max)
                value = (
                    np.column_stack(
                        (
                            transform[0] + r[valid] * np.cos(a[valid]),
                            transform[1] + r[valid] * np.sin(a[valid]),
                        )
                    )
                    .round(3)
                    .tolist()
                )
            elif topic == "/navigation/active_goal":
                value = compose(transform, pose(m.pose))
            else:
                value = [compose(transform, pose(p.pose))[:2] for p in m.poses]
        # A bad numeric sample must not invalidate the whole JSON snapshot.
        if topic != "/scan":
            json.dumps(value, allow_nan=False)
        self.values[topic] = (now, value)

    def snapshot(self, scan_mount=None):
        with self.lock:
            now = self.last_view = time.monotonic()
            if scan_mount and len(scan_mount) == 3 and all(math.isfinite(x) for x in scan_mount):
                self.edges["mid360_scan"] = ("base_footprint", tuple(scan_mount), None)
            data = {
                k: v
                for k, (stamp, v) in self.values.items()
                if now - stamp
                < {
                    "/navigation/active_goal": 3600,
                    "/PowerVoltage": 6,
                    "/scan": 0.6,
                    "/plan": 4,
                    "/cmd_vel": 0.65,
                    "/navigation/cmd_vel_raw": 0.65,
                    "/odom": 0.65,
                }.get(k, 1.5)
            }
            robot = data.get("/robot/state", {})
            nav = data.get("/navigation/state", {})
            live = robot.get("module") == "NAVIGATION" or robot.get("mode") == "NAVIGATION" or bool(nav)
            if robot.get("phase") == "IDLE" and robot.get("module") != "NAVIGATION":
                live = False
            if not live:
                data = {k: v for k, v in data.items() if not (k.startswith("/navigation/") or k == "/scan")}
            if not live or not nav.get("active"):
                for k in list(data):
                    if k == "/navigation/active_goal" or TOPICS[k] == "nav_msgs/msg/Path":
                        del data[k]
            car = self.transform("base_footprint", now) if live else None
            if data.get("/navigation/lio_state", {}).get("ok") is False or (
                "/navigation/lio_state" in self.values and "/navigation/lio_state" not in data
            ):
                car = None
            if robot.get("phase") == "RELOCALIZING" or str(robot.get("detail")).startswith(
                "relocalization_failed"
            ):
                car = None
            relative = None
            if live and not car and data.get("/navigation/lio_state", {}).get("ok") is True:
                relative = self.transform("base_footprint", now, "odom")
            if relative is None:
                self.relative_trail.clear()
            elif not self.relative_trail or math.dist(relative[:2], self.relative_trail[-1]) > 0.035:
                self.relative_trail.append(relative[:2])
            if not car:
                self.trail.clear()
            if not ((car and self.scan_frame == "map") or (relative and self.scan_frame == "odom")):
                data.pop("/scan", None)
            if car and (not self.trail or math.dist(car[:2], self.trail[-1]) > 0.035):
                self.trail.append(car[:2])
            grids = {
                k: id_
                for k, (t, id_, _) in self.grids.items()
                if live and k != "/mapping/merged_map" and (k == "/map" or (car and now - t < 2.5))
            }
            merged = self.grids.get("/mapping/merged_map")
            if live and robot.get("mapping") and merged and now - merged[0] < 3:
                grids["/map"] = merged[1]
            if "/map" not in grids and self.saved and not robot.get("mapping"):
                grids["/map"] = "saved"
            return dict(
                connected=self.connected,
                rx_ms=round((now - self.last_rx) * 1000) if self.last_rx else None,
                addr=urlsplit(self.url).hostname,
                data=data,
                grids=grids,
                car=car,
                car_delay=round(self.car_delay(now), 1) if car else 0,
                relative=relative,
                relativeTrail=list(self.relative_trail),
                relativeScan=data.pop("/scan", None) if relative else None,
                trail=list(self.trail) if car else [],
                errors=sorted(self.bad),
            )

    def serve(self):
        while True:
            if time.monotonic() - self.last_view > 5:
                time.sleep(0.25)
                continue
            ws = None
            try:
                ws = websocket.create_connection(
                    self.url,
                    timeout=6,
                    subprotocols=["foxglove.sdk.v1"],
                    http_no_proxy=[urlsplit(self.url).hostname],
                )
                self.listen(ws)
            except (OSError, websocket.WebSocketException, ValueError, KeyError, struct.error) as exc:
                print("Bridge:", type(exc).__name__, flush=True)
            finally:
                self.reset()
                if ws:
                    ws.close(timeout=0.5)
            time.sleep(1)

    def listen(self, ws):
        channels, subscribed, last = {}, {}, {}
        next_id = 0
        map_since = 0
        ws.settimeout(5)
        while time.monotonic() - self.last_view < 5:
            # Avoid a volatile subscription before the map server starts.
            robot = self.values.get("/robot/state", (0, {}))[1]
            nav = self.values.get("/navigation/state", (0, {}))[1]
            now = time.monotonic()
            # A subscription made before the map server is volatile and can miss the only
            # publication. Subscribe again once navigation is up so the bridge asks for the latch.
            if (
                robot.get("module") == "NAVIGATION"
                and not robot.get("mapping")
                and nav.get("ready")
                and "/map" not in self.grids
                and now - map_since > 3
            ):
                stale = [i for i, k in subscribed.items() if k == "/map"]
                if stale:
                    ws.send(json.dumps(dict(op="unsubscribe", subscriptionIds=stale)))
                    for i in stale:
                        del subscribed[i]
            pending = []
            for cid, topic in channels.items():
                if topic in subscribed.values():
                    continue
                if topic == "/map" and not (
                    robot.get("mapping") or "NAVIGATION" in (robot.get("module"), robot.get("mode"))
                ):
                    continue
                next_id += 1
                subscribed[next_id] = topic
                if topic == "/map":
                    map_since = now
                pending.append(dict(id=next_id, channelId=cid))
            if pending:
                ws.send(json.dumps(dict(op="subscribe", subscriptions=pending)))
            packet = ws.recv()
            if not packet:
                return
            if isinstance(packet, str):
                info = json.loads(packet)
                if info["op"] == "advertise":
                    for ch in info["channels"]:
                        if (
                            ch["topic"] in TOPICS
                            and ch.get("encoding") == "cdr"
                            and ch.get("schemaName") == TOPICS[ch["topic"]]
                        ):
                            channels[ch["id"]] = ch["topic"]
                elif info["op"] == "unadvertise":
                    for cid in info["channelIds"]:
                        topic = channels.pop(cid, None)
                        subscribed = {i: k for i, k in subscribed.items() if k != topic}
                continue
            if packet[0] != 1 or len(packet) < 13:
                continue
            topic = subscribed.get(struct.unpack_from("<I", packet, 1)[0])
            now = time.monotonic()
            if topic is None or (topic.endswith("/costmap") and now - last.get(topic, -1) < 0.45):
                continue
            try:
                msg = TYPES.deserialize_cdr(packet[13:], TOPICS[topic])
                with self.lock:
                    self.put(topic, msg, now)
                    self.connected = True
                    self.last_rx = now
                    last[topic] = now
                    self.bad.discard(topic)
            except Exception:
                with self.lock:
                    self.bad.add(topic)


CATALOG_ERRORS = (subprocess.SubprocessError, OSError, ValueError, TypeError, KeyError)


def map_key(name):
    return "jetson-" + hashlib.sha256(name.encode()).hexdigest()[:16]


def vehicle_catalog(url):
    return {
        map_key(name): (decode_map(cfg, raw, name), cfg, raw, pcd)
        for name, cfg, raw, pcd in read_vehicle(url)
    }


def keep_catalog(server):
    """Fetch the car's maps when its selected one is missing, e.g. the car was off at start."""
    while True:
        time.sleep(5)
        feed, link = server.feed, server.link
        if not link.linked() or not link.selected or map_key(link.selected) in feed.remote:
            continue
        if feed.catalog_lock.acquire(False):
            try:
                feed.remote = vehicle_catalog(feed.url)
            except CATALOG_ERRORS:
                pass
            finally:
                feed.catalog_lock.release()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_POST(self):
        host = self.headers.get("Host")
        link = self.server.link
        if (
            not link
            or self.path != "/command"
            or host != f"127.0.0.1:{self.server.server_port}"
            or self.headers.get("Origin") != "http://" + host
            or self.headers.get("Sec-Fetch-Site") != "same-origin"
            or self.headers.get("Content-Type") != "application/json"
            or self.headers.get("X-Console") != "1"
        ):
            self.send_error(403)
            return
        try:
            n = int(self.headers.get("Content-Length", "0"))
            if not 0 < n <= 2048:
                raise ValueError("非法长度")
            q = json.loads(self.rfile.read(n))
            if not isinstance(q, dict):
                raise ValueError("非法请求")
            if q["action"] == "goal":
                check_point(self.server.feed, q)
            if q["action"] == "locateAt":
                check_pose(self.server.feed, q, link.status().get("selected"))
            if q["action"] in ("selectMap", "resumeMap"):
                entry = self.server.feed.remote.get(q["key"])
                if not entry or not entry[3] or entry[0]["source"] != q["name"]:
                    raise ValueError("请刷新车端地图列表后重选")
            result = link.send(q)
        except (KeyError, TypeError, OSError, OverflowError, ValueError) as e:
            result = dict(ok=False, detail=str(e)[:120])
        self.respond(result, "application/json")

    def do_GET(self):
        host = self.headers.get("Host")
        port = self.server.server_port
        if (
            host not in (f"127.0.0.1:{port}", f"localhost:{port}")
            or self.headers.get("Sec-Fetch-Site") == "cross-site"
        ):
            self.send_error(403)
            return
        feed = self.server.feed
        path = urlsplit(self.path).path
        mime = "application/json"
        if path == "/state":
            control = self.server.link.status() if self.server.link else {}
            result = feed.snapshot(control.get("scanMount"))
            result["control"] = control
            result["writable"] = bool(self.server.link)
            link = self.server.link
            result["linked"] = bool(link and link.linked())
            # The local default map is only for the read-only page. With a control link, show the
            # car's own choice or nothing: never an old map that looks like the current one.
            if link and result["grids"].get("/map") == "saved":
                key = map_key(link.selected) if link.selected else None
                if key in feed.remote:
                    result["grids"]["/map"] = key
                else:
                    del result["grids"]["/map"]
        elif path == "/ticket":
            result = self.server.link.status() if self.server.link else {}
        elif path == "/maps":
            error = None
            if (
                self.server.vehicle_maps
                and self.path == "/maps?refresh"
                and self.headers.get("Sec-Fetch-Site") == "same-origin"
            ):
                if not feed.catalog_lock.acquire(False):
                    error = "正在同步"
                else:
                    try:
                        feed.remote = vehicle_catalog(feed.url)
                    except CATALOG_ERRORS:
                        error = "车端读取失败，显示已有副本"
                    finally:
                        feed.catalog_lock.release()
            items = []
            remote = feed.remote
            for k, (g, cfg, _, pcd) in {**feed.library, **remote}.items():
                items.append(
                    dict(
                        key=k,
                        name=g["source"],
                        vehicle=k in remote,
                        w=g["w"],
                        h=g["h"],
                        r=g["r"],
                        pcd=pcd,
                        default=bool(feed.saved and feed.saved["source"] == k),
                    )
                )
            result = dict(items=items, enabled=self.server.vehicle_maps, error=error)
        elif path.startswith(("/preview/", "/export/")):
            key = unquote(path.split("/")[-1])
            entry = feed.library.get(key) or feed.remote.get(key)
            if not entry:
                self.send_error(404)
                return
            result, cfg, raw, _ = entry
            if path.startswith("/export/"):
                buf = io.BytesIO()
                with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as archive:
                    archive.writestr(Path(result["source"]).name + ".yaml", yaml.safe_dump(cfg))
                    archive.writestr(Path(cfg["image"]).name, raw)
                mime = "application/zip"
                result = buf.getvalue()
        elif path.startswith("/grid/"):
            key = path[6:]
            with feed.lock:
                result = (
                    feed.remote[key][0]
                    if key in feed.remote
                    else feed.saved
                    if key == "saved"
                    else next((g for _, id_, g in feed.grids.values() if id_ == key), None)
                )
            if not result:
                self.send_error(404)
                return
        elif path in ("/", "/app.js", "/panel.js", "/style.css", "/icons.svg",
                      "/replay.html", "/replay.js", "/replay-data.js"):
            file = HERE / (path[1:] or "index.html")
            mime = {
                ".html": "text/html",
                ".js": "text/javascript",
                ".css": "text/css",
                ".svg": "image/svg+xml",
            }[file.suffix]
            result = file.read_bytes()
        else:
            self.send_error(404)
            return
        self.respond(result, mime)

    def respond(self, result, mime):
        body = result if isinstance(result, bytes) else json.dumps(result, allow_nan=False).encode()
        self.send_response(200)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; img-src 'self' data:; connect-src 'self'; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'",
        )
        self.end_headers()
        self.wfile.write(body)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8787)
    ap.add_argument("--bridge", default="ws://192.168.2.172:8765")
    ap.add_argument("--map", type=Path, default=DEFAULT_MAP)
    ap.add_argument("--control-ssh", action="store_true")
    ap.add_argument("--domain", type=int, default=182)
    ap.add_argument("--manual-high", action="store_true")
    ap.add_argument("--vehicle-maps", action="store_true")
    args = ap.parse_args()
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    server.vehicle_maps = args.vehicle_maps
    if server.vehicle_maps:
        from map_store import read_vehicle
    server.link = None
    if args.control_ssh:
        from link import Link, check_point, check_pose

        server.link = Link(args.bridge, args.domain, args.manual_high)
        from calibration import start_local

        start_local(urlsplit(args.bridge).hostname, args.domain)
    server.feed = Feed(args.bridge, args.map)
    if args.vehicle_maps:
        try:
            server.feed.remote = vehicle_catalog(args.bridge)
        except CATALOG_ERRORS:
            print("车端地图读取失败，车连上后自动重试", flush=True)
        if server.link:
            threading.Thread(target=keep_catalog, args=(server,), daemon=True).start()
    threading.Thread(target=server.feed.serve, daemon=True).start()
    print(f"http://127.0.0.1:{args.port}", flush=True)
    server.serve_forever()
