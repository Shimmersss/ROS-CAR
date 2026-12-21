"""Numerical tests only. No ROS, bag playback, or hardware."""

from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from calibrate_navigation import analyze, window


def braking():
    t = np.arange(101) / 50
    v = 0.1 * np.clip((1.4 - t) / 0.2, 0, 1)
    z = np.zeros_like(t)
    wheel = np.c_[t, v, z, np.cumsum(v) * 0.02, z, z]
    return {
        "/cmd_vel": np.c_[t, 0.1 * (t < 1), z],
        "/joy": np.c_[t, t >= 0.9],
        "/odom": wheel,
        "/navigation/lio_odom": wheel,
    }


def test_timed_stop():
    (e,) = analyze(braking(), {})["stops"]
    assert e["valid"]
    assert e["b_to_zero_s"] == pytest.approx(0.1)
    assert e["residual_m"] == pytest.approx(0.03, abs=0.0002)
    assert e["b_to_stop_m"] == pytest.approx(0.04, abs=0.0002)
    assert e["zero_to_10pct_drop_s"] == pytest.approx(0.22, abs=0.021)


@pytest.mark.parametrize("topic", ["/odom", "/cmd_vel"])
def test_gaps_do_not_count(topic):
    rows = braking()
    rows[topic] = np.delete(rows[topic], np.arange(54, 68), axis=0)
    (e,) = analyze(rows, {})["stops"]
    assert not e["valid"] and "residual_m" not in e


def test_b_missing_and_interruption():
    rows = braking()
    del rows["/joy"]
    (e,) = analyze(rows, {})["stops"]
    assert e["valid"] and "b_to_stop_m" not in e
    rows["/cmd_vel"][65:, 1] = 0.1
    assert not analyze(rows, {})["stops"][0]["valid"]


@pytest.mark.parametrize("sign, side", [(1, "left"), (-1, "right")])
def test_lio_fit_rear_axle(sign, side):
    t = np.arange(0, 8, 0.04)
    yaw = sign * 0.2 * t
    x = 0.5 * np.sin(0.2 * t) + 0.1 * np.cos(yaw)
    y = sign * 0.5 * (1 - np.cos(yaw)) + 0.1 * np.sin(yaw)
    a = np.c_[t, 0.1 + 0 * t, 0.2 * sign + 0 * t, x, y, yaw]
    rows = {"/odom": a, "/navigation/lio_odom": a}
    assert "lio_radius_m" not in analyze(rows, {})["arcs"][0]
    (r,) = analyze(rows, {"rear_xy_in_base_m": [-0.1, 0.0]})["arcs"]
    assert r["side"] == side
    assert r["lio_radius_m"] == pytest.approx(0.5)
    assert r["wheel_radius_m"] == pytest.approx(0.5)


def test_geometry_and_reference():
    cfg = dict(
        straight=[[0, 1, 0.11]],
        rear_xy_in_base_m=[-0.1, 0],
        body=dict(front_m=0.25, back_m=0.05, width_m=0.21, wheelbase_m=0.14),
    )
    r = analyze(braking(), cfg)
    assert r["unpad_footprint_base_m"][0] == pytest.approx([0.15, 0.105])
    assert r["runs"][0]["wheel_scale_candidate"] == pytest.approx(1.1)
    cfg["body"]["width_m"] = -1
    with pytest.raises(ValueError):
        analyze(braking(), cfg)


def test_scan_stationary_only():
    rows = braking()
    rows["/scan"] = np.c_[rows["/odom"][:, 0], np.ones((101, 4))]
    cfg = dict(boxes=[[1.5, 1.9, "left", 0.98]])
    assert analyze(rows, cfg)["box_checks"][0]["error_m"] == pytest.approx(0.02)
    rows["/scan"][:, 2] = np.nan
    assert "error_m" not in analyze(rows, cfg)["box_checks"][0]
    with pytest.raises(ValueError):
        analyze(rows, dict(boxes=[[0, 0.5, "left", 0.9]]))


def test_window_rejects_ambiguous_time():
    a = np.array([[0.0, 1.0], [0.1, 2.0], [0.1, 3.0], [0.2, 4.0]])
    assert window(a, 0.01, 0.19) is None
    assert window(a, -0.1, 0.19) is None


def test_map_transform_and_mount():
    rows = braking()
    rows["/tf"] = np.array([[t, 1, 2, np.pi / 2] for t in (1.55, 1.6, 1.8)])
    cfg = dict(
        rear_xy_in_base_m=[-0.1, 0], lidar_xyz_from_rear_m=[0.08, 0, 0.3], map_checks=[[1.5, 1.9, [1.0, 2.0]]]
    )
    r = analyze(rows, cfg)
    assert r["lidar_xyz_in_base_m"] == pytest.approx([-0.02, 0.0, 0.3])
    assert r["map_checks"][0]["error_xy_m"] == pytest.approx([0.0, 0.131])
    del rows["/tf"]
    with pytest.raises(ValueError):
        analyze(rows, cfg)


def test_deceleration():
    assert analyze(braking(), {})["stops"][0]["deceleration_mps2"] == pytest.approx(0.5)


@pytest.mark.parametrize("speed", [.1, .3, .5])
def test_neutral_stop_binned_without_button(speed):
    from calibrate_navigation import brake_groups
    rows = braking()
    rows["/joy"][:, 1] = 0
    for topic in ("/cmd_vel", "/odom"):
        rows[topic][:, 1] *= speed / .1
    (event,) = analyze(rows, {})["stops"]
    events = [event, dict(event, valid=False), dict(event, steady_straight=False),
              dict(event, approach_mps=-speed)]
    for gear, residual, button in brake_groups(events):
        assert residual == ([event["residual_m"]] if gear == speed else [])
        assert not button
