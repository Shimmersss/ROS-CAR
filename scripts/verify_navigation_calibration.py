"""Read-only regression check of the 2026-12-17 navigation calibration evidence."""

import argparse
import csv
import hashlib
import json
import math
import sqlite3
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore

from calibrate_navigation import analyze, brake_groups, distance, read_bag, window

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "docs/demo/data/20261217"


def compare(expected, actual, key):
    if isinstance(expected, dict) and isinstance(actual, dict) and expected.keys() == actual.keys():
        for k in expected:
            compare(expected[k], actual[k], f"{key}.{k}")
    elif isinstance(expected, list) and isinstance(actual, list) and len(expected) == len(actual):
        for i, (a, b) in enumerate(zip(expected, actual)):
            compare(a, b, f"{key}[{i}]")
    elif isinstance(expected, float) and isinstance(actual, (float, int)):
        if not math.isclose(expected, actual, rel_tol=1e-7, abs_tol=1e-9):
            raise ValueError(f"{key}: expected {expected}, got {actual}")
    elif expected != actual:
        raise ValueError(f"{key}: expected {str(expected)[:120]}, got {str(actual)[:120]}")


def matched_arcs(cmd, wheel):
    results = []
    for speed, threshold in ((.15, .28), (.50, .45)):
        for sign in (1, -1):
            ids = np.flatnonzero((abs(cmd[:, 1] - speed) < .015) & (cmd[:, 2] * sign >= threshold))
            for run in np.split(ids, np.flatnonzero(np.diff(ids) > 1) + 1):
                if len(run) < 2:
                    continue
                a, b = cmd[run[[0, -1]], 0]
                if b - a < 4 or window(cmd, a, b) is None or window(wheel, a, b) is None:
                    continue
                seg = wheel[(wheel[:, 0] > a + .5) & (wheel[:, 0] < b)]
                radii = abs(seg[:, 1] / seg[:, 2])
                results.append(dict(side="left" if sign == 1 else "right", start_s=a, end_s=b,
                                    command_mps=speed, median_command_rps=float(np.median(cmd[run, 2])),
                                    wheel_radius_m_p10_p50_p90=np.percentile(radii, [10, 50, 90]).tolist()))
    return results


def release_times(path):
    types = get_typestore(Stores.ROS2_HUMBLE)
    last = None
    with Reader(path) as bag:
        for c, stamp, data in bag.messages(connections=[c for c in bag.connections if c.topic == "/joy"]):
            msg = types.deserialize_cdr(data, c.msgtype)
            t = (stamp - bag.start_time) * 1e-9
            pos = abs(msg.axes[1])
            if last and 0 < t - last[0] < .05 and last[1] > .12 >= pos and msg.buttons[4]:
                yield t
            last = t, pos


def forward_table(path, rows, stops):
    releases = list(release_times(path))
    cmd, wheel = rows["/cmd_vel"], rows["/odom"]
    for e in stops:
        v, t = e["approach_mps"], e["zero_s"]
        if v <= 0:
            continue
        r = max(u for u in releases if 0 <= t - u < .2)
        # Only this full-stick series reaches identifiable command plateaus.
        peak = max(cmd[(cmd[:, 0] > t - .5) & (cmd[:, 0] < t), 1])
        speed, = [s for s in (.1, .3, .5) if abs(peak - s) < .001]
        w = max(abs(window(wheel, t - .25, t)[:, 2]))
        steer = max(abs(cmd[(cmd[:, 0] >= t - .25) & (cmd[:, 0] < t), 2]))
        reasons = []
        residual = total = duration = ""
        if e["valid"]:
            end = e["stopped_s"]
            residual = round(e["residual_m"] * 100, 2)
            total = round(distance(window(wheel, r, end)) * 100, 2)
            duration = round(end - t, 3)
        else:
            moving = cmd[(cmd[:, 0] > t) & (abs(cmd[:, 1:3]).max(1) >= 1e-5)][0]
            seg = wheel[(wheel[:, 0] >= t) & (wheel[:, 0] < moving[0])]
            quiet = seg[(abs(seg[:, 1]) < .01) & (abs(seg[:, 2]) < .04)]
            if moving[1] >= 0 or not len(quiet) or moving[0] - quiet[0, 0] >= .3:
                raise ValueError(f"Unexpected interrupted stop at {t}")
            reasons.append("停稳确认不足0.30秒即倒车")
        if abs(v - speed) > .1 * speed:
            reasons.append("进场速度偏离目标超过10%")
        if w >= .05:
            reasons.append("角速度峰值达到或超过0.05 rad/s")
        eligible = e["eligible_forward_mps"] == speed
        yield list(map(str, [round(t, 4), speed, round(v, 4), round(w, 5), round((t-r)*1000, 1),
                             residual, total, duration, round(steer, 4), "是" if eligible else "否",
                             "、".join(reasons)]))


def verify(root):
    dataset = json.loads((DATA / "observations.json").read_text())
    config = json.loads((DATA / "measurements.json").read_text())
    g = dataset["geometry"]
    compare(config["body"], dict(front_m=g["length_m"] - g["rear_overhang_m"],
                                 back_m=g["rear_overhang_m"], width_m=g["width_m"],
                                 wheelbase_m=g["wheelbase_m"]), "body")
    compare(g["front_overhang_m"], config["body"]["front_m"] - g["wheelbase_m"], "front overhang")
    compare(g["length_m"], g["lidar_from_tail_m"] + g["lidar_from_front_m"], "length")
    compare(g["lidar_xyz_from_rear_m"][0], g["lidar_from_tail_m"] - g["rear_overhang_m"], "lidar x")
    ids = [b["id"] for b in dataset["bags"]]
    compare(5, len(set(ids)), "distinct bags")
    compare(5, len(ids), "bag count")
    if "nav-cal-20261217-172143-60aea3" not in ids:
        raise ValueError("Missing three-gear recording in manifest")
    for ref in dataset["bags"]:
        name = ref["id"]
        path = root / name / "bag"
        files = list(path.glob("*.db3"))
        if len(files) != 1:
            raise ValueError(f"{path}: expected one DB3 recording, found {len(files)}")
        db = files[0]
        with db.open("rb") as f:
            h = hashlib.sha256()
            for block in iter(lambda: f.read(1024 * 1024), b""):
                h.update(block)
        compare(ref["db3_sha256"], h.hexdigest(), name + ".sha256")
        with sqlite3.connect(db.resolve().as_uri() + "?mode=ro&immutable=1", uri=True) as con:
            compare("ok", con.execute("pragma integrity_check").fetchone()[0], name)
            counts = dict(con.execute("select name,count(*) from topics join messages "
                                      "on topics.id=messages.topic_id group by name"))
            duration = con.execute("select (max(timestamp)-min(timestamp))*1e-9 from messages").fetchone()[0]
        compare(ref["counts"], counts, name + ".counts")
        compare(ref["duration_s"], round(duration, 3), name + ".duration_s")
        rows = read_bag(path)
        result = analyze(rows, config)
        compare(ref["peak_absolute_wheel_mps"], result["peak_wheel_mps"], name + ".peak")
        for e in result["stops"]:
            e["eligible_forward_mps"] = next((s for s, group, _ in brake_groups([e]) if group), None)
        for k in ("stops", "arcs"):
            compare(ref[k], result[k], name + "." + k)
        if name == "nav-cal-20261217-165916-5f3c32":
            compare(ref["matched_speed_arcs"], matched_arcs(rows["/cmd_vel"], rows["/odom"]), name + ".turns")
        if name == "nav-cal-20261217-172143-60aea3":
            with (DATA / "forward-review.csv").open(encoding="utf-8-sig") as f:
                expected = list(csv.reader(f))[1:]
            compare(expected, list(forward_table(path, rows, result["stops"])), name + ".csv")
        groups = [len(group) for _, group, _ in brake_groups(result["stops"])]
        print(name, "OK", "eligible stops", groups)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT / "artifacts/navigation-calibration")
    verify(parser.parse_args().root)
