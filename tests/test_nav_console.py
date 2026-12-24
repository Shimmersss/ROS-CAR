"""Local web viewer checks, including the exact messages sent to the bridge."""

import json
import math
import struct
import sys
import time
from pathlib import Path
from types import SimpleNamespace as Obj

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from nav_console.server import Feed, TYPES, TOPICS


@pytest.fixture
def feed(tmp_path):
    return Feed("ws://127.0.0.1:12345", tmp_path / "absent.yaml")


def test_receive_only(feed):
    channel = dict(id=10, topic="/control/state", encoding="cdr", schemaName=TOPICS["/control/state"])
    other = dict(channel, id=11, topic="/clicked_point")
    value = TYPES.types[channel["schemaName"]](data='{"authority_state":"DISARMED"}')
    raw = bytes(TYPES.serialize_cdr(value, channel["schemaName"]))
    packets = iter(
        [json.dumps(dict(op="advertise", channels=[channel, other])), struct.pack("<BIQ", 1, 1, 0) + raw, b""]
    )
    outbound = []
    feed.snapshot()
    feed.listen(Obj(settimeout=lambda t: None, recv=lambda: next(packets), send=outbound.append))
    assert [json.loads(m) for m in outbound] == [
        dict(op="subscribe", subscriptions=[dict(id=1, channelId=10)])
    ]
    assert feed.snapshot()["data"]["/control/state"]["authority_state"] == "DISARMED"
    feed.reset()
    assert feed.snapshot()["data"] == {} and not feed.connected


def test_transforms_and_scan(feed):
    t = time.monotonic()
    feed.edges["odom"] = ("map", (1, 2, math.pi / 2), t)
    feed.edges["base_footprint"] = ("odom", (1, 0, 0), t)
    feed.edges["mid360_scan"] = ("base_footprint", (0, 0, 0), None)
    feed.put("/robot/state", Obj(data='{"mode":"NAVIGATION"}'), t)
    feed.put(
        "/scan",
        Obj(
            header=Obj(frame_id="mid360_scan"),
            ranges=[1, np.inf, np.nan, 0.01],
            angle_min=0,
            angle_increment=0.1,
            range_min=0.1,
            range_max=10,
        ),
        t,
    )
    assert feed.snapshot()["data"]["/scan"] == [[1, 4]]
    assert feed.snapshot()["car"] == pytest.approx([1, 3, math.pi / 2])
    assert feed.transform("base_footprint", t + 2) is None
    feed.edges["odom"] = ("mid360_scan", (0, 0, 0), t)
    assert feed.snapshot()["car"] is None


def test_old_goal_and_pose_hidden(feed):
    t = time.monotonic()
    feed.put("/navigation/state", Obj(data='{"active":true}'), t)
    feed.values["/plan"] = (t, [[2, 3]])
    feed.values["/navigation/active_goal"] = (t, [2, 3, 0])
    feed.put("/navigation/state", Obj(data='{"active":false}'), t)
    assert "/plan" not in feed.snapshot()["data"]
    assert "/navigation/active_goal" not in feed.snapshot()["data"]
    feed.edges["base_footprint"] = ("map", (1, 1, 0), t)
    feed.values["/navigation/lio_state"] = (t - 2, {"ok": True})
    assert feed.snapshot()["car"] is None
    feed.put("/robot/state", Obj(data='{"phase":"IDLE","generation":2}'), t)
    assert "/navigation/state" not in feed.snapshot()["data"]


def test_local_map_orientation(tmp_path):
    (tmp_path / "floor.pgm").write_bytes(b"P5\n2 2\n255\n" + bytes([0, 205, 254, 0]))
    cfg = tmp_path / "floor.yaml"
    cfg.write_text(
        "image: floor.pgm\nresolution: 0.05\norigin: [0,0,0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.19"
    )
    f = Feed("ws://127.0.0.1", cfg)
    import base64

    assert base64.b64decode(f.saved["data"]) == bytes([0, 100, 100, 255])
    assert f.snapshot()["grids"] == {"/map": "saved"}
    f.put("/robot/state", Obj(data='{"mapping":true,"generation":3}'), time.monotonic())
    assert not f.snapshot()["grids"]


def test_loaded_idle_odom_never_overlays_map(feed):
    t = time.monotonic()
    feed.put("/robot/state", Obj(data='{"phase":"IDLE","module":"NAVIGATION"}'), t)
    feed.put("/navigation/lio_state", Obj(data='{"ok":true}'), t)
    feed.edges["base_footprint"] = ("odom", (2, 1, 0), t)
    scan = Obj(
        header=Obj(frame_id="base_footprint"),
        ranges=[1.0],
        angle_min=0,
        angle_increment=0.1,
        range_min=0.1,
        range_max=10,
    )
    feed.put("/scan", scan, t)
    v = feed.snapshot()
    assert v["car"] is None and v["relative"] == (2, 1, 0)
    assert v["relativeScan"] == [[3, 1]] and "/scan" not in v["data"]
    feed.edges["odom"] = ("map", (10, 0, 0), t)
    v = feed.snapshot()
    assert v["relative"] is None and v["relativeScan"] is None and "/scan" not in v["data"]
    feed.put("/scan", scan, t)
    assert feed.snapshot()["data"]["/scan"] == [[13, 1]]
    feed.put("/navigation/lio_state", Obj(data='{"ok":false}'), t)
    assert "/scan" not in feed.snapshot()["data"]


def test_late_tf_never_blinks_a_ready_car(feed):
    t = time.monotonic()

    def at(age, ready):
        feed.put("/robot/state", Obj(data='{"phase":"IDLE","module":"NAVIGATION"}'), t)
        feed.put("/navigation/state", Obj(data=json.dumps(dict(ready=ready))), t)
        feed.edges["odom"] = ("map", (1, 0, 0), t - age)
        feed.edges["base_footprint"] = ("odom", (2, 1, 0), t)
        return feed.snapshot()

    assert at(0.1, True)["car"] == (3, 1, 0) and at(0.1, True)["car_delay"] < 1
    late = at(3, True)
    assert late["car"] == (3, 1, 0) and late["car_delay"] >= 3  # drawn, with its delay
    assert at(3, False)["car"] is None  # the car itself is unsure
    assert at(7, True)["car"] is None
    feed.values["/navigation/state"] = (t - 2, dict(ready=True))
    feed.edges["odom"] = ("map", (1, 0, 0), t - 3)
    assert feed.snapshot()["car"] is None  # its last word is old
    # The position from before a relocalization is not shown as the new one.
    assert at(0.1, True)["car"]
    feed.put("/robot/state", Obj(data='{"phase":"RELOCALIZING","module":"NAVIGATION"}'), t)
    feed.put("/robot/state", Obj(data='{"phase":"IDLE","module":"NAVIGATION"}'), t)
    assert feed.snapshot()["car"] is None


def test_live_grid_survives_until_fetched(feed):
    t = time.monotonic()
    feed.put("/robot/state", Obj(data='{"phase":"IDLE","module":"NAVIGATION"}'), t)
    origin = Obj(position=Obj(x=0, y=0), orientation=Obj(x=0, y=0, z=0, w=1))
    msg = Obj(
        header=Obj(frame_id="map"),
        info=Obj(width=2, height=1, resolution=0.05, origin=origin),
        data=np.array([0, 100], dtype=np.int8),
    )
    feed.put("/map", msg, t)
    assert feed.snapshot()["grids"]["/map"] == feed.grids["/map"][1]


def test_goal_requires_live_free_grid_and_no_existing_task(feed):
    from nav_console.link import check_point
    from nav_console.server import grid

    t = time.monotonic()
    feed.values["/robot/state"] = (t, dict(mode="NAVIGATION"))
    feed.values["/navigation/state"] = (t, dict(ready=True, active=False))
    feed.edges["base_footprint"] = ("map", (0, 0, 0), t)
    g = grid(3, 1, 1.0, (0, 0, math.pi / 2), np.array([0, -1, 100], dtype="int8"), "/map")
    feed.grids["/map"] = (t, "latest", g)
    q = dict(x=-0.2, y=0.5, grid="latest")
    check_point(feed, q)
    for change in [dict(grid="saved"), dict(y=-0.1), dict(y=1.2), dict(y=2.5), dict(x=float("nan"))]:
        with pytest.raises(ValueError):
            check_point(feed, dict(q, **change))
    feed.values["/navigation/state"][1]["active"] = True
    with pytest.raises(ValueError):
        check_point(feed, q)


def test_gear_and_path_cleanup(feed):
    t = time.monotonic()
    feed.put("/navigation/state", Obj(data='{"active":true}'), t)
    feed.put("/navigation/speed_gear", Obj(data='{"gear":2,"speed_mps":0.3}'), t)
    feed.values["/received_global_plan"] = (t, [[1, 1], [2, 2]])
    assert feed.snapshot()["data"]["/navigation/speed_gear"]["gear"] == 2
    feed.put("/navigation/state", Obj(data='{"active":false}'), t)
    assert "/received_global_plan" not in feed.snapshot()["data"]


def test_readonly_rejects_even_same_origin(feed):
    import http.client
    import threading
    from nav_console.server import Handler, ThreadingHTTPServer

    with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as httpd:
        httpd.feed = feed
        httpd.link = None
        worker = threading.Thread(target=httpd.serve_forever, daemon=True)
        worker.start()
        try:
            for origin, link in [
                ("http://127.0.0.1:" + str(httpd.server_port), None),
                ("https://other.test", object()),
            ]:
                httpd.link = link
                conn = http.client.HTTPConnection(*httpd.server_address, timeout=2)
                conn.request(
                    "POST",
                    "/command",
                    "{}",
                    {
                        "Origin": origin,
                        "Sec-Fetch-Site": "same-origin",
                        "Content-Type": "application/json",
                        "X-Console": "1",
                    },
                )
                assert conn.getresponse().status == 403
                conn.close()
        finally:
            httpd.shutdown()
            worker.join()


def test_map_override_is_paired_and_persistent(tmp_path, monkeypatch):
    from nav_console import selection as s

    root = tmp_path / "ROSCAR-maps"
    root.mkdir()
    monkeypatch.setattr(s, "ROOT", root)
    monkeypatch.setattr(s, "CONFIG", tmp_path)
    monkeypatch.setattr(s, "CHOICE", tmp_path / "selection.json")
    # Synthetic bundles: real maps live outside Git and are absent in CI.
    names = ["map_a", "map_b_final"]
    for i, name in enumerate(names):
        (root / (name + ".pgm")).write_bytes(b"P5\n4 3\n255\n" + bytes([254, 0, 205, 254] * 3))
        (root / (name + ".yaml")).write_text(
            f"image: {name}.pgm\nresolution: 0.05\norigin: [{i}.0, -1.0, 0.0]\n"
            "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
        points = np.array([[0, 0, 0.2], [1, i, 0.4]], dtype="<f4")
        (root / (name + ".pcd")).write_bytes(
            b"VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
            b"WIDTH 2\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 2\nDATA binary\n" + points.tobytes())
    for name in names:
        s.select(name)
        assert s.selected() == name and s.resolve() == root / (name + ".yaml")
        assert s.CHOICE.stat().st_mode & 0o777 == 0o600
    with pytest.raises(ValueError):
        s.select("../other")
    (root / (names[0] + ".pcd")).write_bytes(b"bad")
    with pytest.raises((ValueError, KeyError)):
        s.select(names[0])
    assert s.selected() == names[1]
    (root / (names[1] + ".yaml")).open("a").write("\n# changed")
    with pytest.raises(ValueError):
        s.resolve()


def test_mapping_identity_never_applies_to_saved_map(feed):
    t = time.monotonic()
    feed.put("/robot/state", Obj(data='{"phase":"IDLE","module":"NAVIGATION","mapping":true,"generation":1}'), t)
    feed.put("/navigation/lio_state", Obj(data='{"ok":true}'), t)
    feed.edges["base_footprint"] = ("odom", (2, 1, 0), t)
    view = feed.snapshot([0.05, 0., 0.])
    assert view["car"] == pytest.approx((2, 1, 0)) and view["relative"] is None
    assert feed.transform("mid360_scan", t) == pytest.approx((2.05, 1, 0))
    feed.put("/robot/state", Obj(data='{"phase":"IDLE","module":"NAVIGATION","mapping":false,"generation":2}'), t)
    feed.edges["base_footprint"] = ("odom", (2, 1, 0), t)
    assert feed.snapshot()["car"] is None


def test_merged_preview_only_in_mapping(feed):
    now = time.monotonic()
    feed.put("/robot/state", Obj(data='{"module":"NAVIGATION","mapping":true}'), now)
    feed.grids["/map"] = (now, "local", {})
    feed.grids["/mapping/merged_map"] = (now, "union", {})
    assert feed.snapshot()["grids"] == {"/map": "union"}
    feed.grids["/mapping/merged_map"] = (now - 5, "old", {})
    assert feed.snapshot()["grids"] == {"/map": "local"}
    feed.put("/robot/state", Obj(data='{"module":"NAVIGATION","mapping":false}'), now)
    feed.grids["/map"] = (now, "nav", {})
    feed.grids["/mapping/merged_map"] = (now, "late", {})
    assert feed.snapshot()["grids"] == {"/map": "nav"}


def test_operator_pose_only_on_the_selected_navigation_map(feed):
    import hashlib
    from nav_console.link import check_pose
    from nav_console.server import grid

    t = time.monotonic()
    feed.values["/robot/state"] = (t, dict(mode="IDLE"))
    g = grid(3, 1, 1.0, (0, 0, 0), np.array([0, -1, 100], dtype="int8"), "chosen")
    key = "jetson-" + hashlib.sha256(b"chosen").hexdigest()[:16]
    feed.remote[key] = (g, {}, b"", None)
    feed.saved = (g,)
    q = dict(x=0.5, y=0.5, yaw=1.0, grid=key)
    # Idle: the console shows the car's selected map file.
    check_pose(feed, q, "chosen")
    bad = [dict(x=1.5), dict(x=2.5), dict(x=9.0), dict(yaw=4.0), dict(yaw=float("nan")), dict(x="1"), dict(grid="saved")]
    for change in bad:
        with pytest.raises(ValueError):
            check_pose(feed, dict(q, **change), "chosen")
    with pytest.raises(ValueError):
        check_pose(feed, q, "other")
    # Navigation loaded: only the live /map the car publishes.
    feed.values["/robot/state"] = (t, dict(mode="IDLE", module="NAVIGATION"))
    feed.grids["/map"] = (t, "latest", g)
    check_pose(feed, dict(q, grid="latest"), "chosen")
    with pytest.raises(ValueError):
        check_pose(feed, q, "chosen")
    feed.values["/robot/state"] = (t, dict(mode="IDLE", module="NAVIGATION", mapping=True))
    with pytest.raises(ValueError):
        check_pose(feed, dict(q, grid="latest"), "chosen")


def test_latched_navigation_map_survives_authorization_only(feed):
    def robot(**values):
        feed.put("/robot/state", Obj(data=json.dumps(dict(dict(module="NAVIGATION", mapping=False), **values))), 1)

    robot(generation=3, mode="IDLE")
    feed.grids["/map"] = feed.grids["/global_costmap/costmap"] = (1, "7", {})
    robot(generation=4, mode="NAVIGATION")  # LB+Y
    assert list(feed.grids) == ["/map"]
    robot(generation=4, mode="IDLE", module=None)  # reload: another map may be selected
    assert not feed.grids
    feed.grids["/map"] = (1, "8", {})
    robot(generation=5, module="NAVIGATION", mapping=True)
    assert not feed.grids


def test_missed_map_is_requested_again(feed, monkeypatch):
    clock = [100.0]
    monkeypatch.setattr("nav_console.server.time", Obj(monotonic=lambda: clock[0], time_ns=time.time_ns))
    kinds = {k: dict(id=i, topic=k, encoding="cdr", schemaName=TOPICS[k])
             for i, k in enumerate(("/robot/state", "/navigation/state", "/map"), 10)}

    def state(sub, topic, **values):
        raw = TYPES.serialize_cdr(TYPES.types[TOPICS[topic]](data=json.dumps(values)), TOPICS[topic])
        return struct.pack("<BIQ", 1, sub, 0) + bytes(raw)

    robot = state(1, "/robot/state", module="NAVIGATION", mapping=False, generation=1)
    nav = state(2, "/navigation/state", ready=True)
    packets = iter([json.dumps(dict(op="advertise", channels=list(kinds.values()))), robot, nav, nav, nav, b""])

    def recv():
        clock[0] += 1.6
        feed.last_view = clock[0]
        return next(packets)

    feed.last_view = clock[0]
    sent = []
    feed.listen(Obj(settimeout=lambda t: None, recv=recv, send=lambda m: sent.append(json.loads(m))))
    assert [m["op"] for m in sent] == ["subscribe", "subscribe", "unsubscribe", "subscribe"], sent
    assert sent[1]["subscriptions"] == [dict(id=3, channelId=12)] and sent[2]["subscriptionIds"] == [3]
    assert sent[3]["subscriptions"] == [dict(id=4, channelId=12)]


def until(check, limit=8.0):
    end = time.monotonic() + limit
    while not check():
        assert time.monotonic() < end, "timed out"
        time.sleep(0.02)


def test_control_link_reconnects_and_never_sends_late(tmp_path, monkeypatch):
    from nav_console import link as module

    monkeypatch.setattr(module, "RETRY_S", 0.3)
    count, seen, hold = tmp_path / "count", tmp_path / "seen", tmp_path / "hold"
    relay = tmp_path / "relay.py"
    # First connection drops after a few tickets, as when the car is switched off.
    relay.write_text(
        "import json,os,sys,threading,time\n"
        f"count,seen,hold={str(count)!r},{str(seen)!r},{str(hold)!r}\n"
        "n=int(open(count).read()) if os.path.exists(count) else 0\n"
        "open(count,'w').write(str(n+1))\n"
        "def read():\n"
        "    for line in sys.stdin:\n"
        "        open(seen,'a').write(line)\n"
        "        print(json.dumps(dict(ack=json.loads(line)['id'],ok=True)),flush=True)\n"
        "while n and os.path.exists(hold): time.sleep(.02)\n"
        "threading.Thread(target=read,daemon=True).start()\n"
        "for i in range(10 if n==0 else 10**6):\n"
        "    print(json.dumps(dict(ticket=str(i),selected='yard')),flush=True); time.sleep(.04)\n"
    )
    hold.touch()
    real = module.subprocess.Popen
    started = []

    def fake(command, **kw):
        assert command[0] == "ssh"
        started.append(real([sys.executable, str(relay)], **kw))
        return started[-1]

    monkeypatch.setattr(module.subprocess, "Popen", fake)
    link = module.Link("ws://192.168.2.172:8765", 182, False)
    try:
        until(lambda: link.status().get("ticket"))
        assert link.linked() and link.selected == "yard"
        until(lambda: len(started) == 2)
        # Reconnecting: the choice is remembered, but nothing may wait in the new pipe.
        assert not link.linked() and link.status() == {} and link.selected == "yard"
        for action in ("goal", "stop", "estop"):
            with pytest.raises(ValueError):
                link.send(dict(action=action, client="page-0001"))
        hold.unlink()
        until(lambda: link.status().get("ticket"))
        assert link.send(dict(action="stop", client="page-0001"))["ok"]
        assert [json.loads(x)["action"] for x in seen.read_text().splitlines()] == ["stop"]
    finally:
        monkeypatch.setattr(module, "RETRY_S", 3600)
        for p in started:
            p.kill()


def test_old_default_map_never_stands_in_for_the_cars_choice(feed):
    import http.client
    import threading
    from nav_console.server import Handler, ThreadingHTTPServer, map_key

    feed.saved = dict(source="old")
    feed.remote = {map_key("yard"): ({}, {}, b"", True)}

    def shown(link):
        with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as httpd:
            httpd.feed, httpd.link = feed, link
            worker = threading.Thread(target=httpd.serve_forever, daemon=True)
            worker.start()
            try:
                conn = http.client.HTTPConnection(*httpd.server_address, timeout=2)
                conn.request("GET", "/state")
                state = json.loads(conn.getresponse().read())
                conn.close()
                return state["grids"].get("/map"), state["linked"]
            finally:
                httpd.shutdown()
                worker.join()

    def link(selected, up):
        return Obj(status=lambda: {}, linked=lambda: up, selected=selected)

    assert shown(None) == ("saved", False)  # read-only page keeps its local copy
    assert shown(link(None, False)) == (None, False)
    assert shown(link("yard", False)) == (map_key("yard"), False)
    assert shown(link("missing", True)) == (None, True)
