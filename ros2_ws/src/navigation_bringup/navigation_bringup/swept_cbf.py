"""Continuous swept-braking signed distance barrier and 2D safe command projection.

Matches the exact rear-axle circular-arc kinematics of motion_guard/safety.py
while upgrading binary sweep_hit() into a continuous signed clearance h(x, u)
suitable for CBF-guided MPPI and minimum-deviation safety projection.
Pure Python/NumPy (no ROS imports).
"""
from dataclasses import dataclass
import math
from typing import Iterable

import numpy as np

from .conformal_envelope import ConformalTube
from .online_sysid import DynamicsEstimate


STATIONARY_LINEAR_MPS = 0.005
MAX_GUARD_CURVATURE = 1.0 / 0.30
PATH_STEP_M = 0.02


@dataclass(frozen=True)
class ShieldLimits:
    """Geometry and braking parameters aligned with motion_guard SafetyConfig."""
    length_m: float = 0.34
    width_m: float = 0.22
    margin_m: float = 0.03
    rear_axle_x_m: float = -0.07
    reaction_s: float = 1.35
    deceleration_mps2: float = 0.30
    max_linear_mps: float = 0.50
    max_reverse_mps: float = 0.30
    max_angular_rps: float = 0.84
    min_turn_radius_m: float = 0.35


def _stopping_distance(speed: float, reaction_s: float, decel: float, extra_stop_m: float = 0.0) -> float:
    return speed * reaction_s + (speed * speed) / (2.0 * decel) + extra_stop_m


def _clip_curvature(v: float, w: float) -> float:
    if abs(v) < 1e-9:
        return 0.0
    return max(-MAX_GUARD_CURVATURE, min(MAX_GUARD_CURVATURE, w / v))


def build_arcs(
    v: float,
    w: float,
    measured_vw: tuple[float, float],
    emitted_vw: Iterable[tuple[float, float]],
    dyn_est: DynamicsEstimate | None = None,
) -> tuple[tuple[float, float], ...]:
    """Construct committed + requested braking arcs matching safety.PathMotion.build.

    When dyn_est is provided, also includes the predicted asymmetric curvature arc
    so the shield anticipates real wheel behavior rather than nominal symmetry.
    """
    measured_v, measured_w = measured_vw
    arcs: list[tuple[float, float]] = [(a, _clip_curvature(a, b)) for a, b in emitted_vw if a]
    moving = abs(measured_v) > STATIONARY_LINEAR_MPS
    if moving:
        arcs.append((measured_v, _clip_curvature(measured_v, measured_w)))
    if v:
        bend = _clip_curvature(v, w)
        arcs.append((v, bend))
        if dyn_est is not None:
            k_real = _clip_curvature(1.0, dyn_est.effective_curvature(bend))
            arcs.append((v, k_real))
        if moving and measured_v * v > 0.0:
            speed = math.copysign(max(abs(v), abs(measured_v)), v)
            now = _clip_curvature(measured_v, measured_w)
            arcs.extend(((speed, bend), (speed, now), (speed, 0.5 * (bend + now))))
            if dyn_est is not None:
                k_real = _clip_curvature(1.0, dyn_est.effective_curvature(bend))
                arcs.extend(((speed, k_real), (speed, 0.5 * (k_real + now))))
    return tuple(dict.fromkeys(arcs))


def swept_signed_clearance(
    points_body: np.ndarray,
    arcs: Iterable[tuple[float, float]],
    half_x: float,
    half_y: float,
    rear_axle_x_m: float,
    reaction_s: float,
    decel: float,
    extra_stop_m: float = 0.0,
    path_step_m: float = PATH_STEP_M,
    early_exit_negative: bool = False,
) -> float:
    """Minimum Euclidean signed distance from obstacle points to the swept padded body.

    Returns > 0 when clear, 0 on boundary contact, and < 0 on penetration.
    Matches motion_guard.safety.sweep_hit sign exactly when extra_stop_m=0 and
    path_step_m=PATH_STEP_M.
    """
    arc_list = list(arcs)
    if len(points_body) == 0 or not arc_list:
        return math.inf

    # Filter out obstacle points outside the maximum possible braking sweep radius
    max_speed = max(abs(v) for v, _ in arc_list)
    max_reach = math.hypot(half_x, half_y) + 2.0 * abs(rear_axle_x_m) + _stopping_distance(
        max_speed, reaction_s, decel, extra_stop_m
    ) + 0.05
    r2 = points_body[:, 0] ** 2 + points_body[:, 1] ** 2
    pts = points_body[r2 <= max_reach * max_reach]
    if len(pts) == 0:
        return math.inf

    x = pts[:, 0] - rear_axle_x_m
    y = pts[:, 1]
    min_sd = math.inf

    for v, bend in arc_list:
        distance = _stopping_distance(abs(v), reaction_s, decel, extra_stop_m)
        steps = max(2, math.ceil(distance / path_step_m) + 1)
        s = math.copysign(1.0, v) * np.linspace(0.0, distance, steps)[:, None]
        turn = bend * s
        dx = x - s * np.sinc(turn / math.pi)
        dy = y - s * np.sinc(turn / (2.0 * math.pi)) * np.sin(0.5 * turn)
        cos_t = np.cos(turn)
        sin_t = np.sin(turn)
        along = dx * cos_t + dy * sin_t + rear_axle_x_m
        across = dy * cos_t - dx * sin_t

        qx = np.abs(along) - half_x
        qy = np.abs(across) - half_y
        outside = np.hypot(np.maximum(qx, 0.0), np.maximum(qy, 0.0))
        inside = np.minimum(np.maximum(qx, qy), 0.0)
        arc_min = float(np.min(outside + inside))
        if arc_min < min_sd:
            min_sd = arc_min
            if early_exit_negative and min_sd < 0.0:
                return min_sd
    return min_sd


def _batch_arc_prefix_clearance(
    points_body: np.ndarray,
    curvatures: np.ndarray,
    direction_sign: float,
    max_dist: float,
    half_x: float,
    half_y: float,
    rear_axle_x_m: float,
    step_m: float = 0.035,
) -> tuple[np.ndarray, int]:
    """Compute cumulative minimum signed clearance along prefix arcs for many curvatures at once.

    Returns (prefix_min (C, S), steps). For any stopping distance d <= max_dist,
    prefix_min[c, idx] with idx = ceil(d * (steps - 1) / max_dist) is a conservative
    lower bound on the Euclidean signed clearance along arc c up to distance d.
    """
    num_c = len(curvatures)
    steps = max(2, math.ceil(max_dist / step_m) + 1)
    if len(points_body) == 0 or num_c == 0:
        return np.full((num_c, steps), math.inf, dtype=float), steps

    max_reach = math.hypot(half_x, half_y) + 2.0 * abs(rear_axle_x_m) + max_dist + 0.05
    r2 = points_body[:, 0] ** 2 + points_body[:, 1] ** 2
    pts = points_body[r2 <= max_reach * max_reach]
    if len(pts) == 0:
        return np.full((num_c, steps), math.inf, dtype=float), steps

    x = (pts[:, 0] - rear_axle_x_m)[None, None, :]
    y = pts[:, 1][None, None, :]
    s = (direction_sign * np.linspace(0.0, max_dist, steps))[None, :, None]
    bend = np.asarray(curvatures, dtype=float)[:, None, None]
    turn = bend * s

    safe_t = np.where(np.abs(turn) < 1e-6, 1.0, turn)
    sinc_t = np.where(np.abs(turn) < 1e-6, 1.0 - (turn * turn) / 6.0, np.sin(safe_t) / safe_t)
    half_t = 0.5 * turn
    safe_h = np.where(np.abs(half_t) < 1e-6, 1.0, half_t)
    sinc_h = np.where(np.abs(half_t) < 1e-6, 1.0 - (half_t * half_t) / 6.0, np.sin(safe_h) / safe_h)

    dx = x - s * sinc_t
    dy = y - s * sinc_h * np.sin(half_t)
    cos_t = np.cos(turn)
    sin_t = np.sin(turn)
    along = dx * cos_t + dy * sin_t + rear_axle_x_m
    across = dy * cos_t - dx * sin_t

    qx = np.abs(along) - half_x
    qy = np.abs(across) - half_y
    outside = np.hypot(np.maximum(qx, 0.0), np.maximum(qy, 0.0))
    inside = np.minimum(np.maximum(qx, qy), 0.0)
    sd_step = np.min(outside + inside, axis=2)  # (C, S)
    prefix_min = np.minimum.accumulate(sd_step, axis=1)
    return prefix_min, steps


def project_safe_cmd(
    v_star: float,
    w_star: float,
    points_body: np.ndarray,
    measured_vw: tuple[float, float],
    emitted_vw: Iterable[tuple[float, float]],
    dyn_est: DynamicsEstimate,
    tube: ConformalTube,
    limits: ShieldLimits,
    *,
    w_v: float = 4.0,
    w_k: float = 0.25,
    yaw_margin: float = 0.94,
) -> tuple[float, float, bool, float]:
    """Minimum-deviation 2D projection enforcing h(x, u) >= 0 and wheel yaw limits.

    Uses prefix-arc monotonicity to evaluate all candidate curvatures and speeds
    in a single vectorized NumPy pass. Returns (v_safe, w_safe, was_modified, signed_clearance).
    """
    half_x = 0.5 * limits.length_m + limits.margin_m + tube.pad_long_m
    half_y = 0.5 * limits.width_m + limits.margin_m + tube.pad_lat_m
    max_k = 1.0 / limits.min_turn_radius_m
    yaw_cap = limits.max_angular_rps * yaw_margin
    emitted_tuple = tuple(emitted_vw)

    # Use conservative effective deceleration (LCB when SysID uncertainty is present)
    eff_decel = min(limits.deceleration_mps2, max(0.14, dyn_est.a_brake_lcb))
    measured_v, measured_w = measured_vw

    if abs(v_star) < 1e-4:
        zero_arcs = build_arcs(0.0, 0.0, measured_vw, emitted_tuple, dyn_est)
        extra_z = tube.extra_stopping_m(abs(measured_v))
        h_zero = swept_signed_clearance(
            points_body, zero_arcs, half_x, half_y, limits.rear_axle_x_m,
            limits.reaction_s, eff_decel, extra_z, path_step_m=0.035,
        )
        return 0.0, 0.0, False, h_zero

    speed_cap = limits.max_linear_mps if v_star > 0.0 else limits.max_reverse_mps
    v_nom = max(-speed_cap, min(speed_cap, float(v_star)))
    k_nom = max(-max_k, min(max_k, float(w_star / v_star)))
    extra_nom = tube.extra_stopping_m(max(abs(v_nom), abs(measured_v)))

    # Check committed arcs ONCE (they do not depend on the candidate command)
    committed_arcs = build_arcs(0.0, 0.0, measured_vw, emitted_tuple, dyn_est)
    h_committed = swept_signed_clearance(
        points_body, committed_arcs, half_x, half_y, limits.rear_axle_x_m,
        limits.reaction_s, eff_decel, extra_stop_m=extra_nom,
        path_step_m=0.035, early_exit_negative=True,
    )

    # Fast path: check nominal command alone before building candidate batch
    def _req_bends(k_c: float) -> tuple[float, ...]:
        bend = max(-MAX_GUARD_CURVATURE, min(MAX_GUARD_CURVATURE, k_c))
        k_real = max(-MAX_GUARD_CURVATURE, min(MAX_GUARD_CURVATURE, dyn_est.effective_curvature_ucb(bend)))
        if abs(measured_v) > STATIONARY_LINEAR_MPS and measured_v * v_nom > 0.0:
            now = _clip_curvature(measured_v, measured_w)
            return (bend, k_real, now, 0.5 * (bend + now), 0.5 * (k_real + now))
        return (bend, k_real)

    w_nom = v_nom * k_nom
    k_real_nom = dyn_est.effective_curvature_ucb(k_nom)
    same_dir = (abs(measured_v) > STATIONARY_LINEAR_MPS) and (measured_v * v_nom > 0.0)
    eff_speed_nom = max(abs(v_nom), abs(measured_v)) if same_dir else abs(v_nom)
    if (
        h_committed >= 0.0
        and abs(eff_speed_nom * k_real_nom) <= yaw_cap
        and abs(w_nom) <= yaw_cap
    ):
        req_arcs_nom = build_arcs(v_nom, w_nom, measured_vw, (), dyn_est)
        h_req_nom = swept_signed_clearance(
            points_body, req_arcs_nom, half_x, half_y, limits.rear_axle_x_m,
            limits.reaction_s, eff_decel, extra_stop_m=tube.extra_stopping_m(abs(v_nom)),
            path_step_m=0.035, early_exit_negative=True,
        )
        if h_req_nom >= 0.0:
            return v_nom, w_nom, False, min(h_committed, h_req_nom)

    # If already committed motion itself enters the braking envelope, only (0, 0) is safe
    if h_committed < 0.0:
        return 0.0, 0.0, True, h_committed

    # Vectorized prefix-arc search over 2D (k_offset, speed_scale) grid
    speed_scales = (1.0, 0.85, 0.70, 0.55, 0.40, 0.25, 0.16)
    k_offsets = (0.0, -0.20, 0.20, -0.45, 0.45)
    sign = 1.0 if v_nom > 0.0 else -1.0
    v_min_floor = 0.08

    # Include exact yaw-safe relaxed curvatures so decelerating into a bend opens steering
    # instead of freezing to (0, 0) or violating wheel yaw limits.
    if k_nom >= 0.0:
        gain_ucb = min(1.55, dyn_est.alpha_left + 1.35 * dyn_est.alpha_left_std)
    else:
        gain_ucb = min(1.55, dyn_est.alpha_right + 1.35 * dyn_est.alpha_right_std)
    k_yaw_mag = min(max_k, yaw_cap / max(eff_speed_nom * gain_ucb, 1e-6))
    k_yaw_safe = math.copysign(k_yaw_mag, k_nom) if abs(k_nom) > 1e-6 else 0.0
    cand_ks = [max(-max_k, min(max_k, k_nom + dk)) for dk in k_offsets]
    for k_extra in (k_yaw_safe, 0.5 * k_yaw_safe):
        if all(abs(k_extra - existing) > 1e-3 for existing in cand_ks):
            cand_ks.append(k_extra)
    unique_bends: list[float] = []
    bend_to_row: dict[float, int] = {}
    cand_bend_rows: list[tuple[int, ...]] = []
    for k_c in cand_ks:
        rows = []
        for b in _req_bends(k_c):
            if b not in bend_to_row:
                bend_to_row[b] = len(unique_bends)
                unique_bends.append(b)
            rows.append(bend_to_row[b])
        cand_bend_rows.append(tuple(dict.fromkeys(rows)))

    max_eval_speed = max(abs(v_nom), abs(measured_v) if same_dir else 0.0)
    max_dist = _stopping_distance(max_eval_speed, limits.reaction_s, eff_decel, tube.extra_stopping_m(max_eval_speed))
    step_m = 0.035
    prefix_min, steps = _batch_arc_prefix_clearance(
        points_body, np.asarray(unique_bends, dtype=float), sign, max_dist,
        half_x, half_y, limits.rear_axle_x_m, step_m=step_m,
    )
    inv_step = (steps - 1) / max(max_dist, 1e-9)

    best: tuple[float, float, float, float] | None = None  # (cost, v, w, h)
    for k_c, rows in zip(cand_ks, cand_bend_rows):
        k_real = dyn_est.effective_curvature_ucb(k_c)
        for scale in speed_scales:
            v_mag = abs(v_nom) * scale
            if v_mag < v_min_floor and scale < 1.0:
                continue
            v_c = sign * min(speed_cap, max(v_min_floor, v_mag))
            w_c = v_c * k_c
            eff_speed = max(abs(v_c), abs(measured_v)) if same_dir else abs(v_c)
            if abs(eff_speed * k_real) > yaw_cap or abs(w_c) > yaw_cap:
                continue
            eff_speed = max(abs(v_c), abs(measured_v)) if same_dir else abs(v_c)
            d_c = _stopping_distance(eff_speed, limits.reaction_s, eff_decel, tube.extra_stopping_m(eff_speed))
            idx_c = min(steps - 1, max(0, math.ceil(d_c * inv_step)))
            # Conservative prefix lookup across every arc in the candidate's PathMotion set
            h_req = math.inf
            for r_i in rows:
                val = float(prefix_min[r_i, idx_c])
                if val < h_req:
                    h_req = val
            if h_req >= 0.0:
                cost = w_v * (v_c - v_nom) ** 2 + w_k * (k_c - k_nom) ** 2
                if best is None or cost < best[0]:
                    best = (cost, v_c, w_c, min(h_committed, h_req))
                break

    if best is not None:
        return best[1], best[2], True, best[3]

    # Fallback: safe emergency braking backup command (0, 0)
    return 0.0, 0.0, True, h_committed


def transform_scan_points(
    ranges,
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    tx: float = 0.0,
    ty: float = 0.0,
    tyaw: float = 0.0,
    max_range: float = 2.5,
) -> np.ndarray:
    """Convert valid LaserScan ranges to (N, 2) planar points in base frame.

    Applies rigid planar transform (tx, ty, tyaw) mapping scan_frame -> base_frame.
    Pure NumPy (no ROS imports).
    """
    arr = np.asarray(ranges, dtype=float)
    if len(arr) == 0:
        return np.empty((0, 2), dtype=float)
    r_lo = max(float(range_min), 0.08)
    r_hi = min(float(range_max), float(max_range))
    valid = np.isfinite(arr) & (arr >= r_lo) & (arr <= r_hi)
    if not np.any(valid):
        return np.empty((0, 2), dtype=float)
    idx = np.nonzero(valid)[0]
    angles = float(angle_min) + idx * float(angle_increment)
    rs = arr[idx]
    sx = rs * np.cos(angles)
    sy = rs * np.sin(angles)
    c = math.cos(tyaw)
    s = math.sin(tyaw)
    bx = tx + c * sx - s * sy
    by = ty + s * sx + c * sy
    return np.column_stack((bx, by))
