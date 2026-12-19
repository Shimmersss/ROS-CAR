"""Offline ROS 2 bag analysis. Never imports rclpy, publishes, or writes robot settings."""

import argparse
import json
import math
from pathlib import Path

import numpy as np

TOPICS = {"/odom", "/navigation/lio_odom", "/cmd_vel", "/joy", "/scan", "/tf"}
GAP = 0.2  # reject discontinuous evidence, never bridge a missing stop


def read_bag(path):
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_typestore

    types = get_typestore(Stores.ROS2_HUMBLE)
    rows = {k: [] for k in TOPICS}
    with Reader(path) as bag:
        selected = [c for c in bag.connections if c.topic in TOPICS]
        if not selected:
            raise ValueError("No calibration topics")
        for c, ts, data in bag.messages(connections=selected):
            m = types.deserialize_cdr(data, c.msgtype)
            t = (ts - bag.start_time) * 1e-9
            if c.topic == "/tf":
                for tr in m.transforms:
                    if (tr.header.frame_id, tr.child_frame_id) == ("map", "odom"):
                        p, q = tr.transform.translation, tr.transform.rotation
                        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                        rows["/tf"].append([t, p.x, p.y, yaw])
                continue
            if c.topic == "/joy":
                row = [int(m.buttons[1])] if len(m.buttons) > 1 else []
                if not row:
                    continue
            elif c.topic == "/cmd_vel":
                row = [m.linear.x, m.angular.z]
            elif c.topic == "/scan":
                if m.header.frame_id != "mid360_scan":
                    raise ValueError("Expected mid360_scan, check lidar mounting frame")
                a = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment
                r = np.asarray(m.ranges)
                ok = np.isfinite(r) & (r >= m.range_min) & (r <= m.range_max)
                row = []
                for angle in (0.0, math.pi / 2, math.pi, -math.pi / 2):
                    sector = ok & (np.cos(a - angle) > math.cos(math.radians(3)))
                    row.append(float(np.median(r[sector])) if sector.sum() >= 3 else np.nan)
            else:
                if c.topic == "/navigation/lio_odom" and (m.header.frame_id, m.child_frame_id) != (
                    "odom",
                    "base_footprint",
                ):
                    raise ValueError("Need odom to base_footprint LIO")
                p, q = m.pose.pose.position, m.pose.pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                row = [m.twist.twist.linear.x, m.twist.twist.angular.z, p.x, p.y, yaw]
            if c.topic != "/scan" and not np.isfinite(row).all():
                raise ValueError(f"Invalid {c.topic} at {t}")
            rows[c.topic].append([t, *row])
    arrays = {k: np.asarray(v, float) for k, v in rows.items() if v}
    # Interpolate yaw only after removing the discontinuity at +/- pi.
    if "/navigation/lio_odom" in arrays:
        lio = arrays["/navigation/lio_odom"]
        lio[:, 5] = np.unwrap(lio[:, 5])
    return arrays


def window(data, start, end):
    """Bracket both endpoints and interpolate only across short sampling intervals."""
    if (
        data is None
        or not np.isfinite([start, end]).all()
        or start >= end
        or start < data[0, 0]
        or end > data[-1, 0]
    ):
        return None
    t = data[:, 0]
    part = data[t.searchsorted(start, "right") - 1 : t.searchsorted(end) + 1]
    dt = np.diff(part[:, 0])
    if np.any(dt > GAP) or np.any(dt <= 0):
        return None
    times = np.r_[start, part[1:-1, 0], end]
    return np.column_stack([times] + [np.interp(times, part[:, 0], y) for y in part.T[1:]])


def distance(segment):
    v = abs(segment[:, 1])
    return float(np.sum((v[:-1] + v[1:]) * 0.5 * np.diff(segment[:, 0])))


def stops(wheel, cmd, joy, lio):
    if cmd is None or wheel is None:
        return []
    presses = [] if joy is None else joy[1:, 0][(np.diff(joy[:, 1]) == 1) & (np.diff(joy[:, 0]) <= GAP)]
    events = []
    zero = np.max(abs(cmd[:, 1:3]), axis=1) < 1e-5
    for i in np.flatnonzero(zero[1:] & ~zero[:-1]) + 1:
        t = cmd[i, 0]
        if not 0 < t - cmd[i - 1, 0] <= GAP:
            continue
        pre = window(wheel, t - 0.25, t)
        if pre is None or abs(np.median(pre[:, 1])) < 0.03:
            continue
        event = dict(zero_s=t, approach_mps=float(np.median(pre[:, 1])), valid=False)
        event["steady_straight"] = bool(
            np.max(abs(pre[:, 1] - event["approach_mps"])) <= 0.1 * abs(event["approach_mps"])
            and np.max(abs(pre[:, 2])) < 0.05
        )
        events.append(event)
        after = wheel[(wheel[:, 0] >= t) & (wheel[:, 0] <= t + 5)]
        quiet = (abs(after[:, 1]) < 0.01) & (abs(after[:, 2]) < 0.04)
        for j in np.flatnonzero(quiet & ~np.r_[False, quiet][:-1]):
            end = after[j, 0]
            k = np.searchsorted(after[:, 0], end + 0.3)
            if k >= len(after) or not quiet[j : k + 1].all():
                continue
            until = after[k, 0]
            if (
                window(wheel, t, until) is None
                or window(cmd, t, until) is None
                or not zero[i : cmd[:, 0].searchsorted(until, "right")].all()
            ):
                break
            event.update(
                valid=True, stopped_s=end, residual_m=distance(window(wheel, t, end)) if end > t else 0.0
            )
            if lio is not None:
                segment = window(lio, t, end)
                if segment is not None:
                    event["lio_displacement_m"] = float(np.linalg.norm(segment[-1, 3:5] - segment[0, 3:5]))
            # Only estimate response for a stable approach; already slowing is ambiguous.
            speed = abs(event["approach_mps"])
            if event["steady_straight"]:
                falling = after[(after[:, 0] <= end) & (abs(after[:, 1]) <= 0.9 * speed)]
                if len(falling):
                    event["zero_to_10pct_drop_s"] = falling[0, 0] - t
                    low = np.flatnonzero(abs(falling[:, 1]) <= 0.1 * speed)
                    if len(low) and low[0] >= 3:
                        ramp = falling[: low[0] + 1]
                        if np.all(np.diff(abs(ramp[:, 1])) <= 0.05 * speed):
                            slope = np.polyfit(ramp[:, 0] - t, abs(ramp[:, 1]), 1)[0]
                            if slope < 0:
                                event["deceleration_mps2"] = float(-slope)
            candidates = [p for p in presses if t - 0.5 <= p <= t]
            if len(candidates) == 1:
                b = candidates[0]
                full = window(wheel, b, end)
                between = cmd[(cmd[:, 0] >= b) & (cmd[:, 0] < t)]
                if (
                    full is not None
                    and not np.any(abs(between[:, 1]) < 1e-5)
                    and np.max(np.diff(np.r_[b, between[:, 0], t])) <= GAP
                ):
                    event.update(b_edge_s=b, b_to_zero_s=t - b, b_to_stop_m=distance(full))
            break
        if not event["valid"]:
            event["reason"] = "missing_feedback_or_interrupted_stop"
    return events


def arcs(wheel, lio, rear):
    if wheel is None:
        return []
    outputs = []
    t, v, w = wheel[:, :3].T
    ok = (v > 0.04) & (abs(w) > 0.06)
    for side, sign in [("left", 1), ("right", -1)]:
        ids = np.flatnonzero(ok & (w * sign > 0))
        for run in np.split(ids, np.flatnonzero((np.diff(ids) > 1) | (np.diff(t[ids]) > GAP)) + 1):
            if len(run) < 8 or t[run[-1]] - t[run[0]] < 1.0:
                continue
            r = abs(v[run] / w[run])
            radius = np.median(r)
            if np.percentile(abs(r - radius), 90) > 0.15 * radius:
                continue
            a, b = t[run[0]], t[run[-1]]
            item = dict(side=side, start_s=a, end_s=b, wheel_radius_m=radius)
            outputs.append(item)
            seg = window(lio, a, b)
            if rear is None or seg is None or len(seg) < 8:
                continue
            yaw = np.unwrap(seg[:, 5])
            if sign * (yaw[-1] - yaw[0]) < math.pi / 3:
                continue
            x = seg[:, 3] + rear[0] * np.cos(yaw) - rear[1] * np.sin(yaw)
            y = seg[:, 4] + rear[0] * np.sin(yaw) + rear[1] * np.cos(yaw)
            fit, _, rank, _ = np.linalg.lstsq(np.c_[2 * x, 2 * y, np.ones(len(x))], x * x + y * y, rcond=None)
            radii = np.hypot(x - fit[0], y - fit[1])
            if rank == 3 and np.std(radii) < 0.02:
                item.update(lio_radius_m=float(np.mean(radii)), fit_std_m=float(np.std(radii)))
    return outputs


def analyze(rows, cfg):
    wheel, lio = rows.get("/odom"), rows.get("/navigation/lio_odom")
    rear = cfg.get("rear_xy_in_base_m")
    if rear is not None and (len(rear) != 2 or not np.isfinite(rear).all()):
        raise ValueError("Invalid rear axle offset")
    unknown = set(cfg) - {
        "straight",
        "boxes",
        "map_checks",
        "body",
        "rear_xy_in_base_m",
        "lidar_xyz_from_rear_m",
    }
    if unknown:
        raise ValueError(f"Unknown measurements: {sorted(unknown)}")
    result = dict(
        timebase="bag receipt seconds",
        peak_wheel_mps=float(np.max(np.abs(wheel[:,1]))) if wheel is not None and len(wheel) else None,
        counts={k: len(v) for k, v in rows.items()},
        stops=stops(wheel, rows.get("/cmd_vel"), rows.get("/joy"), lio),
        arcs=arcs(wheel, lio, rear),
        runs=[],
        box_checks=[],
        review_only=True,
    )
    if "body" in cfg:
        b = cfg["body"]
        f, r, width, axle = [b[k] for k in ("front_m", "back_m", "width_m", "wheelbase_m")]
        if not np.isfinite([f, r, width, axle]).all() or min(f, r, width, axle) <= 0 or axle > f:
            raise ValueError("Invalid body dimensions from rear axle")
        result["body"] = b
        if rear is not None:
            result["unpad_footprint_base_m"] = [
                [x + rear[0], y + rear[1]]
                for x, y in ((f, width / 2), (f, -width / 2), (-r, -width / 2), (-r, width / 2))
            ]
    if "lidar_xyz_from_rear_m" in cfg:
        xyz = cfg["lidar_xyz_from_rear_m"]
        if len(xyz) != 3 or not np.isfinite(xyz).all() or xyz[2] <= 0 or rear is None:
            raise ValueError("Check lidar position and rear axle offset")
        result["lidar_xyz_in_base_m"] = [rear[0] + xyz[0], rear[1] + xyz[1], xyz[2]]
    for start, end, actual in cfg.get("straight", []):
        segment = window(wheel, start, end)
        if (
            segment is None
            or not math.isfinite(actual)
            or actual <= 0
            or max(abs(segment[:, 2])) > 0.05
            or min(segment[:, 1]) < -0.01
        ):
            raise ValueError("Need continuous straight forward run and measured distance")
        d = distance(segment)
        if d < 0.1:
            raise ValueError("Insufficient motion")
        item = dict(
            start_s=start,
            end_s=end,
            measured_m=actual,
            wheel_m=d,
            error_percent=100 * (d / actual - 1),
            wheel_scale_candidate=actual / d,
        )
        seg = window(lio, start, end)
        if seg is not None:
            item["lio_displacement_m"] = float(np.linalg.norm(seg[-1, 3:5] - seg[0, 3:5]))
        result["runs"].append(item)
    for start, end, side, expected in cfg.get("boxes", []):
        idx = ["front", "left", "back", "right"].index(side) + 1
        scan = rows.get("/scan")
        seg = window(wheel, start, end)
        if (
            scan is None
            or seg is None
            or np.max(abs(seg[:, 1:3])) > 0.01
            or not math.isfinite(expected)
            or expected <= 0
        ):
            raise ValueError("Need stationary scan and distance from scan origin")
        values = scan[(scan[:, 0] >= start) & (scan[:, 0] <= end), idx]
        good = values[np.isfinite(values)]
        item = dict(
            side=side, expected_m=expected, start_s=start, end_s=end, frames=len(values), hits=len(good)
        )
        if len(good) >= max(5, 0.8 * len(values)):
            item.update(median_m=np.median(good), error_m=np.median(good) - expected)
        result["box_checks"].append(item)
    for start, end, reference in cfg.get("map_checks", []):
        seg = window(lio, start, end)
        tf = rows.get("/tf")
        if tf is None or seg is None or len(reference) != 2 or not np.isfinite(reference).all():
            raise ValueError("Need LIO, map to odom TF and measured base coordinates in map")
        xy = seg[:, 3:5]
        still = window(wheel, start, end)
        if (
            still is None
            or np.max(abs(still[:, 1:3])) > 0.01
            or np.ptp(seg[:, 5]) > 0.03
            or np.max(np.linalg.norm(xy - xy.mean(axis=0), axis=1)) > 0.03
        ):
            raise ValueError("Reference check requires a stationary robot")
        # Stationary comparisons only. Use actual transform observations inside this interval.
        tr = tf[(tf[:, 0] >= start) & (tf[:, 0] <= end)]
        if len(tr) < 3 or not np.isfinite(tr).all():
            raise ValueError("Need three valid map to odom transforms during the interval")
        x, y = np.median(xy, axis=0)
        co, si = np.cos(tr[:, 3]), np.sin(tr[:, 3])
        points = tr[:, 1:3] + np.c_[co * x - si * y, si * x + co * y]
        center = np.median(points, axis=0)
        result.setdefault("map_checks", []).append(
            dict(
                start_s=start,
                end_s=end,
                error_xy_m=(center - reference).tolist(),
                max_deviation_m=float(np.max(np.linalg.norm(points - center, axis=1))),
            )
        )
    return result


def brake_groups(events):
    for speed in (0.1, 0.3, 0.5):
        selected = [e for e in events if e["valid"] and e["steady_straight"]
                    and abs(e["approach_mps"] - speed) <= 0.1 * speed]
        yield (speed, [e["residual_m"] for e in selected],
               [e["b_to_stop_m"] for e in selected if "b_to_stop_m" in e])


def report(rows, result, output):
    import matplotlib

    matplotlib.use("Agg")
    from matplotlib import pyplot as plt

    output.mkdir(parents=True, exist_ok=False)
    (output / "report.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    fig, (ax, speed) = plt.subplots(2, 1, figsize=(10, 7), layout="constrained")
    for key in ("/odom", "/navigation/lio_odom"):
        if key in rows:
            a = rows[key]
            ax.plot(a[:, 3] - a[0, 3], a[:, 4] - a[0, 4], label=key)
    ax.set(xlabel="X from start (m)", ylabel="Y from start (m)", aspect="equal")
    for key in ("/odom", "/cmd_vel"):
        if key in rows:
            a = rows[key]
            speed.step(a[:, 0], a[:, 1], where="post", label=key)
    for e in result["stops"]:
        if e["valid"]:
            speed.axvspan(e["zero_s"], e["stopped_s"], color="orange", alpha=0.35)
            if "b_edge_s" in e:
                speed.axvline(e["b_edge_s"], color="red", ls=":")
    for plot in (ax, speed):
        plot.grid(alpha=0.3)
        if plot.lines:
            plot.legend()
    speed.set(xlabel="Bag time (s)", ylabel="Longitudinal velocity (m/s)")
    fig.savefig(output / "trajectory.png", dpi=145)
    plt.close(fig)
    md = [
        "# 导航标定复核" + ("（合成数据，禁止用于实车）" if result.get("synthetic") else ""),
        "",
        f"数据来源 `{result['source']}`",
        "",
        "仅供复核。时间按录包接收时刻计算，距离用米，速度用米/秒。",
        "红线为匹配的 B 键上升沿，橙色为零指令至轮速稳定。两条轨迹各自平移到起点，未校正初始朝向。",
        "",
        "![轨迹与速度](trajectory.png)",
        "",
        "## 采样",
        "",
        " · ".join(f"`{k}` {n} 帧" for k, n in result["counts"].items()),
        "",
        "## 停车",
        "",
        "| 零指令时刻 | 进场速度 | B 至零指令秒数 | B 至停稳距离 | 零指令后余移 | LIO 余移位移 | 降速 10% 用时 | 减速度 m/s² |",
        "|---|---|---|---|---|---|---|---|",
    ]

    def line(d, keys):
        return "| " + " | ".join(f"{d[k]:.4f}" if k in d else "未测" for k in keys.split()) + " |"

    for e in result["stops"]:
        md.append(
            line(
                e,
                "zero_s approach_mps b_to_zero_s b_to_stop_m residual_m lio_displacement_m zero_to_10pct_drop_s deceleration_mps2",
            )
        )
    md += [
        "",
        "只统计稳定直线前进、实测速度在目标 ±10% 内且停稳的样本。零指令后余移包含松杆停车，"
        "不区分归零原因，也不含摇杆回中到指令归零的延迟。B 键按时间另行关联，两列可重叠。",
        "缺测或中断的停车不能用于缩短保护距离。",
        "",
        "| 前进速度 | 零指令至停稳 | B 键至停稳 |",
        "|---|---|---|",
    ]

    def summary(samples):
        return f"{len(samples)} 次，最大 {max(samples):.3f} m" if samples else "未测"

    for speed, residual, button in brake_groups(result["stops"]):
        md.append(f"| {speed:.2f} m/s | {summary(residual)} | {summary(button)} |")
    md += ["", "## 稳定前进弧段", "", "普通弯道只能提供观测半径。机械最小半径须另行确认转向已达极限。"]
    for side, label in [("left", "左"), ("right", "右")]:
        samples = [e for e in result["arcs"] if e["side"] == side]
        md.append(f"- {label}转 {len(samples)} 段")
        for arc in samples:
            md.append(
                f"  - {arc['start_s']:.2f}–{arc['end_s']:.2f} s，轮速半径 {arc['wheel_radius_m']:.3f} m，"
                + (
                    f"后轴 LIO 拟合 {arc['lio_radius_m']:.3f} m"
                    if "lio_radius_m" in arc
                    else "未核验后轴轨迹"
                )
            )
    md += ["", "## 尺量复核", "", "轮廓未加安全余量。纸箱误差仅作扫描方向核对，不能替代完整外参标定。"]
    for k, label in [
        ("runs", "直线"),
        ("map_checks", "地图坐标复核"),
        ("box_checks", "纸箱"),
        ("unpad_footprint_base_m", "车体轮廓"),
        ("lidar_xyz_in_base_m", "雷达位置"),
    ]:
        md += [
            "",
            f"### {label}",
            "",
            "```json",
            json.dumps(result.get(k) or "未测", ensure_ascii=False, indent=2),
            "```",
        ]
    (output / "README.md").write_text("\n".join(md) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--synthetic", action="store_true", help="Label the report as synthetic data")
    parser.add_argument("--measurements", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    rows = read_bag(args.bag)
    cfg = json.loads(args.measurements.read_text()) if args.measurements else {}
    result = analyze(rows, cfg)
    result["source"] = args.bag.name
    result["synthetic"] = args.synthetic
    result["measurements"] = cfg
    report(rows, result, args.out)
    print(args.out / "README.md")
