"""Pure-Python unit tests for OnlineAsymmetricSysID, AdaptiveConformalEnvelope, swept_cbf, and cbf_mppi_core."""
import math
import sys
import time
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "ros2_ws/src/navigation_bringup"))
sys.path.insert(0, str(ROOT / "ros2_ws/src/motion_guard"))

from motion_guard.safety import SafetyConfig, sweep_hit
from navigation_bringup.cbf_mppi_core import ConformalCBFMppiController, MPPIConfig, OccupancySDF
from navigation_bringup.conformal_envelope import AdaptiveConformalEnvelope
from navigation_bringup.online_sysid import DynamicsEstimate, OnlineAsymmetricSysID, predict_batch
from navigation_bringup.swept_cbf import ShieldLimits, project_safe_cmd, swept_signed_clearance, transform_scan_points


def test_online_sysid_converges_asymmetric_and_brake():
    dt = 0.05
    est = OnlineAsymmetricSysID(
        dt=dt,
        prior=DynamicsEstimate(alpha_left=1.0, alpha_right=1.0, bias_k=0.0, gamma_k=0.65, gamma_v=0.30, a_brake=0.35, delay_steps=2),
    )
    true_dyn = DynamicsEstimate(alpha_left=0.95, alpha_right=1.19, bias_k=-0.02, gamma_k=0.70, gamma_v=0.32, a_brake=0.25, delay_steps=2)

    state = np.array([[0.0, 0.0, 0.0, 0.0, 0.0]])
    delay_q = [(0.0, 0.0), (0.0, 0.0)]
    rng = np.random.default_rng(42)

    for k in range(360):
        # Alternate left/right turns and periodic coast-to-stop segments
        phase = k % 120
        if phase < 40:
            v_cmd, k_cmd = 0.35, 1.4  # left turn
        elif phase < 80:
            v_cmd, k_cmd = 0.35, -1.4  # right turn
        elif phase < 100:
            v_cmd, k_cmd = 0.0, 0.0   # coasting brake
        else:
            v_cmd, k_cmd = 0.28, 0.0

        est.push_command(v_cmd, k_cmd)
        delay_q.append((v_cmd, k_cmd))
        v_d, k_d = delay_q.pop(0)
        state = predict_batch(state, np.array([[v_d, k_d]]), true_dyn, dt=dt)
        v_meas = float(state[0, 3]) + float(rng.normal(0.0, 0.002))
        w_meas = float(state[0, 3] * state[0, 4]) + float(rng.normal(0.0, 0.006))
        out = est.update(v_meas, w_meas)

    assert abs(out.alpha_left - 0.95) < 0.08
    assert abs(out.alpha_right - 1.19) < 0.10
    assert abs(out.a_brake - 0.25) < 0.08
    assert 0.65 <= out.alpha_left <= 1.60
    assert 0.65 <= out.alpha_right <= 1.60


def test_online_sysid_stationary_stays_bounded():
    est = OnlineAsymmetricSysID(dt=0.05)
    for _ in range(100):
        est.push_command(0.0, 0.0)
        out = est.update(0.0, 0.0)
    assert out.alpha_left == pytest.approx(1.0)
    assert out.alpha_right == pytest.approx(1.0)
    assert out.a_brake == pytest.approx(0.35)


def test_conformal_envelope_coverage_under_shift():
    rng = np.random.default_rng(7)
    env = AdaptiveConformalEnvelope(target_alpha=0.05, eta=0.05, window=60, warmup_samples=10, max_pad_m=0.35)
    for k in range(600):
        scale = 0.02 if k < 300 else 0.08  # sudden 4x distribution shift
        e_long = abs(float(rng.normal(0.0, scale)))
        e_lat = abs(float(rng.normal(0.0, 0.7 * scale)))
        tube = env.update_scores(e_long, e_lat)
    # Theorem 1: long-run joint coverage close to 1 - alpha = 0.95 despite mid-run shift
    assert 0.90 <= tube.empirical_coverage <= 0.99
    assert tube.pad_long_m > 0.05


def test_swept_signed_clearance_matches_safety_sweep_hit():
    cfg = SafetyConfig(
        length_m=0.34, width_m=0.22, margin_m=0.03,
        max_linear_mps=0.52, max_reverse_mps=0.32, max_angular_rps=0.84,
        reaction_s=1.35, deceleration_mps2=0.30,
    )
    half_x = 0.5 * cfg.length_m + cfg.margin_m
    half_y = 0.5 * cfg.width_m + cfg.margin_m
    rear_axle = -0.07

    rng = np.random.default_rng(123)
    arcs = [(0.35, 0.0), (0.30, 1.5), (0.30, -1.8), (-0.20, 1.2)]
    for _ in range(40):
        pts = rng.uniform([-1.2, -1.2], [1.6, 1.2], size=(12, 2))
        for arc in arcs:
            hit = sweep_hit(pts, [arc], cfg, rear_axle)
            sd = swept_signed_clearance(pts, [arc], half_x, half_y, rear_axle, cfg.reaction_s, cfg.deceleration_mps2)
            assert (sd <= 0.0) == hit


def test_project_safe_cmd_leaves_safe_and_fixes_unsafe():
    limits = ShieldLimits()
    dyn = DynamicsEstimate()
    tube = AdaptiveConformalEnvelope().tube

    far_pts = np.array([[2.8, 0.0], [2.9, 0.2]])
    v_s, w_s, mod, h = project_safe_cmd(0.40, 0.20, far_pts, (0.35, 0.15), [(0.35, 0.15)], dyn, tube, limits)
    assert not mod
    assert v_s == pytest.approx(0.40)
    assert h > 0.0

    # Obstacle directly 0.85 m ahead: 0.45 m/s braking sweep hits it, projection must slow or stop
    close_pts = np.array([[0.85, 0.0], [0.85, 0.08], [0.85, -0.08]])
    v_s, w_s, mod, h = project_safe_cmd(0.45, 0.0, close_pts, (0.20, 0.0), [], dyn, tube, limits)
    assert mod
    assert v_s < 0.45


def test_cbf_mppi_core_speed_and_finite():
    grid = np.zeros((60, 120), dtype=np.int8)
    grid[0:6, :] = 100
    grid[-6:, :] = 100
    sdf = OccupancySDF(grid, 0.05, -0.5, -1.5)
    leg = np.column_stack((np.linspace(0.0, 4.0, 40), np.zeros(40)))
    ctrl = ConformalCBFMppiController(MPPIConfig(num_samples=280, horizon=24), ShieldLimits())

    t0 = time.perf_counter()
    for k in range(10):
        v, w, info = ctrl.step((0.1 * k * 0.05, 0.0, 0.0), (0.15, 0.0), [], sdf, grid, leg, +1, k * 0.05)
        assert math.isfinite(v) and math.isfinite(w)
        assert -0.32 <= v <= 0.52
    avg_ms = (time.perf_counter() - t0) * 1000.0 / 10.0
    assert avg_ms < 250.0  # generous ceiling for shared CI runners while catching regressions


def test_vectorized_project_safe_cmd_speed_and_safety():
    limits = ShieldLimits()
    dyn = DynamicsEstimate(alpha_left=0.95, alpha_right=1.19, bias_k=-0.02, a_brake=0.36, a_brake_std=0.04)
    tube = AdaptiveConformalEnvelope().tube
    # Dense corridor obstacle ring forcing the 2D candidate grid search
    xs = np.linspace(0.4, 1.5, 25)
    pts_top = np.column_stack((xs, np.full_like(xs, 0.48)))
    pts_bot = np.column_stack((xs, np.full_like(xs, -0.48)))
    pts_front = np.column_stack((np.full(9, 0.90), np.linspace(-0.20, 0.20, 9)))
    pts = np.vstack((pts_top, pts_bot, pts_front))

    # Warmup call
    project_safe_cmd(0.45, 0.0, pts, (0.30, 0.0), [(0.30, 0.0)], dyn, tube, limits)

    t0 = time.perf_counter()
    iters = 40
    for _ in range(iters):
        v_s, w_s, mod, h = project_safe_cmd(0.45, 0.0, pts, (0.30, 0.0), [(0.30, 0.0)], dyn, tube, limits)
    avg_ms = (time.perf_counter() - t0) * 1000.0 / iters
    assert mod
    assert avg_ms < 30.0  # generous ceiling for shared CI runners while verifying vectorization
    if abs(v_s) > 0.0:
        eff_decel = min(limits.deceleration_mps2, max(0.14, dyn.a_brake_lcb))
        half_x = 0.5 * limits.length_m + limits.margin_m + tube.pad_long_m
        half_y = 0.5 * limits.width_m + limits.margin_m + tube.pad_lat_m
        sd = swept_signed_clearance(
            pts, [(v_s, w_s / v_s)], half_x, half_y, limits.rear_axle_x_m,
            limits.reaction_s, eff_decel, tube.extra_stopping_m(abs(v_s)), path_step_m=0.035,
        )
        assert sd >= -1e-6


def test_online_sysid_fast_downward_brake_and_lcb():
    dt = 0.05
    est = OnlineAsymmetricSysID(dt=dt, prior=DynamicsEstimate(a_brake=0.36, a_brake_std=0.02, delay_steps=1))
    # First cruise unexcited -> uncertainty must grow
    for _ in range(30):
        est.push_command(0.40, 0.0)
        out = est.update(0.40, 0.0)
    assert out.a_brake_std > 0.04
    assert out.a_brake_lcb < out.a_brake

    # Sudden friction drop: brake deceleration drops 0.36 -> 0.18 m/s^2
    v = 0.45
    for _ in range(8):
        est.push_command(0.0, 0.0)
        v = max(0.0, v - 0.18 * dt)
        out = est.update(v, 0.0)
    assert out.a_brake < 0.24
    assert out.a_brake_lcb < 0.21


def test_conformal_kinetic_margin_scales_quadratically():
    env = AdaptiveConformalEnvelope(target_alpha=0.05, eta=0.05, window=40, warmup_samples=8)
    for _ in range(25):
        tube = env.update_scores(0.02, 0.01, speed_mps=0.30)
    assert tube.kin_brake_gain > 0.0
    m_low = tube.extra_stopping_m(0.10)
    m_mid = tube.extra_stopping_m(0.30)
    m_high = tube.extra_stopping_m(0.50)
    assert m_high > m_mid > m_low
    assert (m_high - m_mid) > (m_mid - m_low)


def test_project_safe_cmd_bandwidth_coordinated_yaw_clamp():
    limits = ShieldLimits(max_linear_mps=0.50, max_angular_rps=0.84, min_turn_radius_m=0.50)
    dyn = DynamicsEstimate(
        alpha_left=0.95, alpha_right=1.19, alpha_left_std=0.03, alpha_right_std=0.03,
        a_brake=0.35, a_brake_std=0.02,
    )
    tube = AdaptiveConformalEnvelope().tube
    far_pts = np.array([[4.0, 0.0]])
    # Decelerating from v_meas=0.48 into a sharp right turn k_nom=-2.0 rad/m
    v_nom, w_nom = 0.25, -0.50
    v_s, w_s, mod, _ = project_safe_cmd(
        v_nom, w_nom, far_pts, (0.48, 0.0), [(0.48, 0.0)], dyn, tube, limits, yaw_margin=0.94,
    )
    assert mod
    assert abs(v_s) > 0.05
    k_s = w_s / v_s
    yaw_cap = limits.max_angular_rps * 0.94
    assert max(abs(v_s), 0.48) * abs(dyn.effective_curvature_ucb(k_s)) <= yaw_cap + 1e-6
    assert abs(w_s) <= yaw_cap + 1e-6


def test_transform_scan_points_planar_mount():
    # Single valid return at angle=0, range=1.0 m; mount at (x=0.10, y=-0.05, yaw=+90 deg)
    pts = transform_scan_points(
        [math.inf, 0.05, 1.0, 5.0],
        angle_min=-math.pi / 2,
        angle_increment=math.pi / 2,
        range_min=0.10,
        range_max=10.0,
        tx=0.10,
        ty=-0.05,
        tyaw=math.pi / 2,
        max_range=2.5,
    )
    assert pts.shape == (1, 2)
    # In scan frame: (0.0, 1.0); rotated +90 deg -> (-1.0, 0.0); shifted by (0.10, -0.05) -> (-0.90, -0.05)
    assert pts[0, 0] == pytest.approx(-0.90, abs=1e-6)
    assert pts[0, 1] == pytest.approx(-0.05, abs=1e-6)
