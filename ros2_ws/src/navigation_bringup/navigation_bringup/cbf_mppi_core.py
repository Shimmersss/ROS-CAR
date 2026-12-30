"""Vectorized Swept-CBF Shielded Ackermann MPPI controller core.

Supports unified ablation modes (baseline reactive, no-SysID/conformal,
no-CBF-guidance, and full conformalized Swept-CBF MPPI) on the exact same
vectorized rollout engine for fair apples-to-apples benchmarking.
Pure Python/NumPy/SciPy (no ROS imports).
"""
from dataclasses import dataclass
import math

import numpy as np

try:
    import cv2 as _cv2
    _cv2.setNumThreads(1)
except ImportError:
    _cv2 = None
    from scipy.ndimage import distance_transform_edt

from .conformal_envelope import AdaptiveConformalEnvelope, ConformalTube
from .online_sysid import DynamicsEstimate, OnlineAsymmetricSysID, predict_batch
from .swept_cbf import ShieldLimits, project_safe_cmd


# 3 covering circles along base_footprint x-axis for 0.34 x 0.22 m body
BODY_CIRCLE_X = np.array([-0.10, 0.0, 0.10], dtype=float)
BODY_CIRCLE_R = 0.120  # covers rectangular half-width 0.11 m + corners tightly


@dataclass(frozen=True)
class MPPIConfig:
    dt: float = 0.05
    horizon: int = 24              # 1.2 s preview at 20 Hz
    num_samples: int = 280
    temperature: float = 0.35
    v_std: float = 0.12
    k_std: float = 0.65
    smooth_alpha: float = 0.45     # temporal smoothing of sampled noise
    cbf_beta: float = 0.28         # discrete-time CBF decay rate in (0, 1)
    w_track: float = 16.0
    w_heading: float = 4.5
    w_progress: float = 10.0
    w_speed_ref: float = 1.8
    w_cbf: float = 110.0
    w_col_cbf: float = 650.0
    w_col_std: float = 450.0
    w_yaw: float = 40.0
    w_switch: float = 18.0
    w_dv: float = 2.0
    w_dk: float = 0.4
    min_hold_s: float = 0.70
    use_sysid: bool = True
    use_conformal: bool = True
    use_cbf_cost: bool = True
    use_projection: bool = True
    baseline_heuristics: bool = False  # repo velocity_adapter heuristics (YAW_FEEDBACK_RATIO, pace, etc.)
    enable_internal_escape: bool = True
    stop_tol_m: float = 0.05
    max_pad_m: float = 0.12
    yaw_margin: float = 0.94
    seed: int = 0


class OccupancySDF:
    """2D Euclidean signed distance field built from an occupancy grid."""

    def __init__(self, grid: np.ndarray, resolution: float, origin_x: float, origin_y: float):
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.height, self.width = grid.shape
        self.update_grid(grid)

    def update_grid(self, grid: np.ndarray) -> None:
        occupied = (grid >= 100) | (grid < 0)
        if not np.any(occupied):
            self.sdf = np.full(grid.shape, 10.0, dtype=float)
            self.boundary = np.zeros(grid.shape, dtype=bool)
            return
        if np.all(occupied):
            self.sdf = np.full(grid.shape, -10.0, dtype=float)
            self.boundary = np.zeros(grid.shape, dtype=bool)
            return
        if _cv2 is not None:
            outside = (
                _cv2.distanceTransform((~occupied).astype(np.uint8), _cv2.DIST_L2, _cv2.DIST_MASK_PRECISE).astype(float)
                * self.resolution
            )
            inside = (
                _cv2.distanceTransform(occupied.astype(np.uint8), _cv2.DIST_L2, _cv2.DIST_MASK_PRECISE).astype(float)
                * self.resolution
            )
        else:
            outside = distance_transform_edt(~occupied) * self.resolution
            inside = distance_transform_edt(occupied) * self.resolution
        # Subtract half a cell so 0 lies on the occupied cell boundary
        self.sdf = outside - inside - 0.5 * self.resolution
        # Only surface (boundary) occupied cells can ever be closest to free space
        padded = np.pad(~occupied, 1, constant_values=False)
        adj_free = (
            padded[:-2, 1:-1] | padded[2:, 1:-1]
            | padded[1:-1, :-2] | padded[1:-1, 2:]
            | padded[:-2, :-2] | padded[:-2, 2:]
            | padded[2:, :-2] | padded[2:, 2:]
        )
        self.boundary = occupied & adj_free

    def sample(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Fast nearest-cell SDF lookup; returns -1.0 outside map bounds."""
        cols = ((x - self.origin_x) / self.resolution).astype(np.int32)
        rows = ((y - self.origin_y) / self.resolution).astype(np.int32)
        valid = (cols >= 0) & (cols < self.width) & (rows >= 0) & (rows < self.height)
        c_safe = np.where(valid, cols, 0)
        r_safe = np.where(valid, rows, 0)
        return np.where(valid, self.sdf[r_safe, c_safe], -1.0)

    def obstacle_points_in_body(
        self, pose: tuple[float, float, float], grid: np.ndarray, reach_m: float = 1.65
    ) -> np.ndarray:
        """Extract occupied boundary cell centers within reach_m of pose in body frame."""
        px, py, pyaw = pose
        c0 = max(0, int(math.floor((px - reach_m - self.origin_x) / self.resolution)))
        c1 = min(self.width - 1, int(math.floor((px + reach_m - self.origin_x) / self.resolution)))
        r0 = max(0, int(math.floor((py - reach_m - self.origin_y) / self.resolution)))
        r1 = min(self.height - 1, int(math.floor((py + reach_m - self.origin_y) / self.resolution)))
        if c1 < c0 or r1 < r0:
            return np.empty((0, 2), dtype=float)
        sub = self.boundary[r0:r1 + 1, c0:c1 + 1]
        rows, cols = np.nonzero(sub)
        if len(rows) == 0:
            return np.empty((0, 2), dtype=float)
        ox = self.origin_x + (cols + c0 + 0.5) * self.resolution - px
        oy = self.origin_y + (rows + r0 + 0.5) * self.resolution - py
        c, s = math.cos(pyaw), math.sin(pyaw)
        bx = c * ox + s * oy
        by = -s * ox + c * oy
        mask = (bx * bx + by * by) <= reach_m * reach_m
        return np.column_stack((bx[mask], by[mask]))


def _wrap_angle(angle: np.ndarray) -> np.ndarray:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _closest_segment_dist_sq(px: np.ndarray, py: np.ndarray, seg_pts: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Compute min squared distance from points (K,) to polyline seg_pts (M, 2) and nearest index."""
    if len(seg_pts) == 1:
        dx = px - seg_pts[0, 0]
        dy = py - seg_pts[0, 1]
        return dx * dx + dy * dy, np.zeros(len(px), dtype=np.int32)
    a = seg_pts[:-1]  # (S, 2)
    b = seg_pts[1:]   # (S, 2)
    ab = b - a        # (S, 2)
    ab2 = np.maximum(ab[:, 0] ** 2 + ab[:, 1] ** 2, 1e-9)
    # Vectorized over (K, S)
    dx = px[:, None] - a[None, :, 0]
    dy = py[:, None] - a[None, :, 1]
    t = np.clip((dx * ab[None, :, 0] + dy * ab[None, :, 1]) / ab2[None, :], 0.0, 1.0)
    qx = a[None, :, 0] + t * ab[None, :, 0]
    qy = a[None, :, 1] + t * ab[None, :, 1]
    d2 = (px[:, None] - qx) ** 2 + (py[:, None] - qy) ** 2
    idx = np.argmin(d2, axis=1)
    min_d2 = d2[np.arange(len(px)), idx]
    return min_d2, idx


class ConformalCBFMppiController:
    """Closed-loop controller combining SysID, ACI Conformal Tube, and Swept-CBF MPPI."""

    def __init__(
        self,
        cfg: MPPIConfig,
        limits: ShieldLimits,
        nominal_dyn: DynamicsEstimate | None = None,
    ):
        self.cfg = cfg
        self.limits = limits
        self.nominal_dyn = nominal_dyn if nominal_dyn is not None else DynamicsEstimate()
        self.rng = np.random.default_rng(cfg.seed)

        self.sysid = OnlineAsymmetricSysID(dt=cfg.dt, prior=self.nominal_dyn)
        self.conformal = AdaptiveConformalEnvelope(
            target_alpha=0.05,
            eta=0.06,
            window=50,
            horizon_steps=6,
            init_long_m=0.035,
            init_lat_m=0.025,
            min_pad_m=0.01,
            max_pad_m=cfg.max_pad_m,
            warmup_samples=8,
        )

        self.u_seq = np.zeros((cfg.horizon, 2), dtype=float)
        self.last_gear = 1
        self.last_switch_t = -10.0
        self.pace = 0.0  # used only in baseline_heuristics mode
        self.prev_cmd_vw = (0.0, 0.0)
        self.step_k = 0
        self.projected_count = 0
        self._external_feedback = False
        self._exec_history: list[tuple[int, np.ndarray, float, float]] = []
        self._pinned_ticks = 0
        self._escape_phase = 0  # 0=normal, 1=reverse backoff, 2=zero-cmd handoff settle
        self._escape_ticks = 0
        self._escape_cmd = (0.0, 0.0)
        self.escape_events = 0
        self._last_escape_end_s = -10.0

    def record_executed(self, v_out: float, w_out: float) -> None:
        """Feed the actual post-guard command (/cmd_vel) into SysID & conformal history."""
        self._external_feedback = True
        k_out = (w_out / v_out) if abs(v_out) > 0.04 else 0.0
        self.sysid.push_command(v_out, k_out)
        self.prev_cmd_vw = (v_out, w_out)
        if self._exec_history:
            k_tag, s_tag, _, _ = self._exec_history[-1]
            self._exec_history[-1] = (k_tag, s_tag, float(v_out), float(k_out))

    def reset(self) -> None:
        self.sysid.reset()
        self.conformal.reset()
        self.u_seq[:] = 0.0
        self.last_gear = 1
        self.last_switch_t = -10.0
        self.pace = 0.0
        self.prev_cmd_vw = (0.0, 0.0)
        self.step_k = 0
        self.projected_count = 0
        self._external_feedback = False
        self._exec_history.clear()
        self._pinned_ticks = 0
        self._escape_phase = 0
        self._escape_ticks = 0
        self._escape_cmd = (0.0, 0.0)
        self.escape_events = 0
        self._last_escape_end_s = -10.0

    def _active_dynamics(self) -> DynamicsEstimate:
        return self.sysid.estimate() if self.cfg.use_sysid else self.nominal_dyn

    def _active_tube(self) -> ConformalTube:
        if self.cfg.use_conformal:
            return self.conformal.tube
        return ConformalTube(
            pad_long_m=0.03 if self.cfg.use_cbf_cost else 0.0,
            pad_lat_m=0.02 if self.cfg.use_cbf_cost else 0.0,
            extra_stop_m=0.02 if self.cfg.use_cbf_cost else 0.0,
            alpha_t=0.05,
            empirical_coverage=1.0,
            window_size=0,
        )

    def _predict_multi_step(
        self, state: np.ndarray, est: DynamicsEstimate, steps: int
    ) -> tuple[float, float, float]:
        s = state.reshape(1, 5).copy()
        for t in range(min(steps, len(self.u_seq))):
            u = self.u_seq[t:t + 1]
            s = predict_batch(s, u, est, dt=self.cfg.dt)
        return float(s[0, 0]), float(s[0, 1]), float(s[0, 2])

    def _sample_controls(self, g_ref: int) -> np.ndarray:
        K, H = self.cfg.num_samples, self.cfg.horizon
        raw_v = self.rng.normal(0.0, self.cfg.v_std, size=(K, H))
        raw_k = self.rng.normal(0.0, self.cfg.k_std, size=(K, H))
        # Smooth noise temporally (realistic Ackermann trajectories)
        a = self.cfg.smooth_alpha
        eps_v = np.empty_like(raw_v)
        eps_k = np.empty_like(raw_k)
        eps_v[:, 0] = raw_v[:, 0]
        eps_k[:, 0] = raw_k[:, 0]
        for t in range(1, H):
            eps_v[:, t] = a * eps_v[:, t - 1] + (1.0 - a) * raw_v[:, t]
            eps_k[:, t] = a * eps_k[:, t - 1] + (1.0 - a) * raw_k[:, t]

        v_seq = self.u_seq[None, :, 0] + eps_v
        k_seq = self.u_seq[None, :, 1] + eps_k

        max_k = 1.0 / self.limits.min_turn_radius_m
        # Bias a fraction of samples gently along reference gear to prevent zero-dithering at cusps
        if g_ref > 0:
            v_seq[: K // 4, :] = np.abs(v_seq[: K // 4, :]) + 0.08
        elif g_ref < 0:
            v_seq[: K // 4, :] = -np.abs(v_seq[: K // 4, :]) - 0.06

        v_seq = np.clip(v_seq, -self.limits.max_reverse_mps, self.limits.max_linear_mps)
        k_seq = np.clip(k_seq, -max_k, max_k)
        return np.stack((v_seq, k_seq), axis=-1)

    def _baseline_adapter_limit(
        self, v: float, w: float, points_body: np.ndarray, dt: float
    ) -> tuple[float, float]:
        """Faithful Python counterpart of velocity_adapter.py / mppi.py reactive heuristics."""
        if abs(v) < 1e-4:
            self.pace = max(0.0, self.pace - 0.12 * dt)
            return 0.0, 0.0
        # YAW_FEEDBACK_RATIO = 1.68 from mppi.py
        yaw_cap = min(1.0, self.limits.max_angular_rps / 1.68)
        bend = w / v
        # Preview arc_limit with TIGHTER=1.2 and DRIVER_HOLD_S=0.5
        if len(points_body) > 0:
            half_x = 0.5 * self.limits.length_m + self.limits.margin_m
            half_y = 0.5 * self.limits.width_m + self.limits.margin_m
            axle = self.limits.rear_axle_x_m
            gear = 1.0 if v > 0.0 else -1.0
            s = gear * np.arange(0.0, 1.55, 0.05)
            room = 1.5
            for tighter in (1.0, 1.2):
                turn = bend * tighter * s
                ax = axle + s * np.sinc(turn / math.pi) - axle * np.cos(turn)
                ay = s * np.sinc(turn / (2.0 * math.pi)) * np.sin(0.5 * turn) - axle * np.sin(turn)
                dx = points_body[:, 0] - ax[:, None]
                dy = points_body[:, 1] - ay[:, None]
                ct, st = np.cos(turn)[:, None], np.sin(turn)[:, None]
                hit = ((np.abs(dx * ct + dy * st) <= half_x + 0.025) &
                       (np.abs(dy * ct - dx * st) <= half_y + 0.025)).any(1)
                if hit.any():
                    room = min(room, max(0.0, float(abs(s[hit.argmax()])) - 0.05))
            # approach_speed matching speed_profile.py
            lag = (0.35 + 0.5) * self.limits.deceleration_mps2
            v_arc = math.sqrt(lag * lag + 2.0 * self.limits.deceleration_mps2 * max(0.0, room - 0.05)) - lag
            cap = max(0.10 if v > 0 else 0.08, v_arc)
        else:
            cap = self.limits.max_linear_mps if v > 0 else self.limits.max_reverse_mps

        if abs(v) > cap:
            v = math.copysign(cap, v)
            w = v * bend
        if abs(w) > yaw_cap:
            scale = yaw_cap / abs(w)
            v *= scale
            w *= scale
        # self.pace steering-faster-than-speed clamp from velocity_adapter.py
        pace = max(abs(v), self.pace)
        self.pace = max(0.0, pace - 0.12 * dt)
        if v:
            limit = yaw_cap * abs(v) / max(pace, 1e-6)
            w = max(-limit, min(limit, w))
        return v, w

    def step(
        self,
        pose: tuple[float, float, float],
        measured_vw: tuple[float, float],
        emitted_vw: list[tuple[float, float]],
        sdf: OccupancySDF,
        grid: np.ndarray,
        leg_pts: np.ndarray,
        leg_gear: int,
        now_s: float,
        *,
        scan_points_body: np.ndarray | None = None,
    ) -> tuple[float, float, dict]:
        """Compute one 20 Hz control command (v_cmd, w_cmd) and diagnostics dict."""
        v_meas, w_meas = measured_vw
        k_meas = max(-3.3, min(3.3, w_meas / v_meas)) if abs(v_meas) > 0.08 else 0.0

        # 1. Online SysID & Adaptive Conformal updates
        if self.cfg.use_sysid:
            self.sysid.update(v_meas, w_meas)
        dyn_est = self._active_dynamics()

        if self.cfg.use_conformal:
            L = self.conformal.horizon_steps
            if len(self._exec_history) >= L:
                _, s_old, _, _ = self._exec_history[0]
                cmds_seq = np.array([[vc, kc] for _, _, vc, kc in self._exec_history[:L]], dtype=float)
                if np.max(np.abs(cmds_seq[:, 0])) > 0.06:
                    s_pred = s_old.reshape(1, 5).copy()
                    for t_i in range(L):
                        s_pred = predict_batch(s_pred, cmds_seq[t_i:t_i + 1], dyn_est, dt=self.cfg.dt)
                    dx = pose[0] - float(s_pred[0, 0])
                    dy = pose[1] - float(s_pred[0, 1])
                    pyaw = float(s_pred[0, 2])
                    c_p, s_p = math.cos(pyaw), math.sin(pyaw)
                    mean_speed = float(np.mean(np.abs(cmds_seq[:, 0])))
                    self.conformal.update_scores(
                        abs(c_p * dx + s_p * dy), abs(-s_p * dx + c_p * dy), speed_mps=mean_speed
                    )
                self._exec_history.pop(0)
        tube = self._active_tube()

        # 2. Vectorized MPPI rollout over K samples x H steps
        state0 = np.array([pose[0], pose[1], pose[2], v_meas, k_meas], dtype=float)
        states = np.repeat(state0[None, :], self.cfg.num_samples, axis=0)
        U = self._sample_controls(leg_gear)
        costs = np.zeros(self.cfg.num_samples, dtype=float)

        # Warm-start shift
        H = self.cfg.horizon
        seg_full = np.asarray(leg_pts, dtype=float)
        if len(seg_full) < 2:
            seg_full = np.array([[pose[0], pose[1]], [pose[0] + 0.1, pose[1]]], dtype=float)
        # Slice active local segment around the car to keep _closest_segment_dist_sq O(1)
        d_wp = (seg_full[:, 0] - pose[0]) ** 2 + (seg_full[:, 1] - pose[1]) ** 2
        i0 = int(np.argmin(d_wp))
        lo = max(0, i0 - 3)
        hi = min(len(seg_full), i0 + 36)
        seg_pts = seg_full[lo:hi]
        if len(seg_pts) < 2:
            seg_pts = seg_full[-2:]
        seg_dirs = np.diff(seg_pts, axis=0)
        seg_yaw = np.arctan2(seg_dirs[:, 1], seg_dirs[:, 0])
        goal_pt = seg_full[-1]

        eff_decel = min(
            self.limits.deceleration_mps2,
            max(0.14, dyn_est.a_brake_lcb if self.cfg.use_sysid else self.limits.deceleration_mps2),
        )
        pad_lat = self.limits.margin_m + tube.pad_lat_m
        yaw_cap = self.limits.max_angular_rps * (0.94 if self.cfg.use_sysid else 0.85)
        hold_active = (now_s - self.last_switch_t) < self.cfg.min_hold_s
        v_ref_mag = self.limits.max_linear_mps if leg_gear > 0 else self.limits.max_reverse_mps
        v_ref_mag = min(v_ref_mag, 0.48 if leg_gear > 0 else 0.28)
        start_dist_goal = math.hypot(pose[0] - goal_pt[0], pose[1] - goal_pt[1])

        # Guard-compatible 2-phase post-hold safe escape backoff when pinned against a wall
        if self.cfg.use_projection and self.cfg.enable_internal_escape and leg_gear > 0:
            if self._escape_phase == 0:
                can_escape = (
                    self.escape_events < 3
                    and (now_s - self._last_escape_end_s) >= 3.5
                    and start_dist_goal > 0.45
                )
                if can_escape and abs(self.prev_cmd_vw[0]) < 0.01 and abs(v_meas) < 0.02:
                    self._pinned_ticks += 1
                else:
                    self._pinned_ticks = 0
                if can_escape and self._pinned_ticks >= 11:
                    points_body_esc = sdf.obstacle_points_in_body(pose, grid, reach_m=1.65)
                    max_k_esc = 1.0 / self.limits.min_turn_radius_m
                    ref_idx = min(len(seg_full) - 1, i0 + 10)
                    ref_yaw_idx = min(len(seg_full) - 2, max(0, i0))
                    ref_yaw_esc = math.atan2(
                        seg_full[ref_yaw_idx + 1, 1] - seg_full[ref_yaw_idx, 1],
                        seg_full[ref_yaw_idx + 1, 0] - seg_full[ref_yaw_idx, 0],
                    )
                    best_esc = None
                    for k_esc in np.linspace(-max_k_esc, max_k_esc, 7):
                        v_esc = -0.12
                        w_esc = float(v_esc * k_esc)
                        v_s, w_s, _, h_s = project_safe_cmd(
                            v_esc, w_esc, points_body_esc, measured_vw, emitted_vw,
                            dyn_est, tube, self.limits, yaw_margin=self.cfg.yaw_margin,
                        )
                        if v_s <= -0.08 and h_s >= 0.01:
                            # Score by predicted alignment with upcoming corridor centerline
                            s_test = np.array([[pose[0], pose[1], pose[2], v_s, w_s / v_s]], dtype=float)
                            u_test = np.array([[v_s, w_s / v_s]], dtype=float)
                            for _ in range(12):
                                s_test = predict_batch(s_test, u_test, dyn_est, dt=self.cfg.dt)
                            yaw_err_e = abs(math.remainder(float(s_test[0, 2]) - ref_yaw_esc, math.tau))
                            d_center = math.hypot(
                                float(s_test[0, 0]) - seg_full[ref_idx, 0],
                                float(s_test[0, 1]) - seg_full[ref_idx, 1],
                            )
                            score_e = 1.4 * yaw_err_e + 0.5 * d_center
                            if best_esc is None or score_e < best_esc[0]:
                                best_esc = (score_e, (v_s, w_s))
                    if best_esc is not None:
                        self._escape_phase = 1
                        self._escape_ticks = 14
                        self._escape_cmd = best_esc[1]
                        self._pinned_ticks = 0
                        self.escape_events += 1
                        self.u_seq[:] = 0.0

            if self._escape_phase in (1, 2):
                points_body_esc = sdf.obstacle_points_in_body(pose, grid, reach_m=1.65)
                if self._escape_phase == 1:
                    v_cmd, w_cmd, _, h_safe = project_safe_cmd(
                        self._escape_cmd[0], self._escape_cmd[1], points_body_esc,
                        measured_vw, emitted_vw, dyn_est, tube, self.limits,
                        yaw_margin=self.cfg.yaw_margin,
                    )
                    self._escape_ticks -= 1
                    if self._escape_ticks <= 0 or abs(v_cmd) < 0.05:
                        self._escape_phase = 2
                        self._escape_ticks = 11
                else:
                    v_cmd, w_cmd, h_safe = 0.0, 0.0, math.inf
                    self._escape_ticks -= 1
                    if self._escape_ticks <= 0:
                        self._escape_phase = 0
                        self._pinned_ticks = 0
                        self._last_escape_end_s = now_s
                        self.u_seq[:] = 0.0
                k_cmd = (w_cmd / v_cmd) if abs(v_cmd) > 0.04 else 0.0
                if not self._external_feedback:
                    self.sysid.push_command(v_cmd, k_cmd)
                if self.cfg.use_conformal:
                    self._exec_history.append((self.step_k, state0.copy(), float(v_cmd), float(k_cmd)))
                self.prev_cmd_vw = (v_cmd, w_cmd)
                self.step_k += 1
                return v_cmd, w_cmd, {
                    "v_star": v_cmd,
                    "w_star": w_cmd,
                    "modified": True,
                    "h_safe": h_safe if math.isfinite(h_safe) else 10.0,
                    "alpha_left": dyn_est.alpha_left,
                    "alpha_right": dyn_est.alpha_right,
                    "bias_k": dyn_est.bias_k,
                    "a_brake": dyn_est.a_brake,
                    "gamma_v": dyn_est.gamma_v,
                    "gamma_k": dyn_est.gamma_k,
                    "pad_long_m": tube.pad_long_m,
                    "pad_lat_m": tube.pad_lat_m,
                    "alpha_t": tube.alpha_t,
                    "conformal_cov": tube.empirical_coverage,
                }

        # Initial barrier h_0 from current pose
        def _eval_clearance(st: np.ndarray, include_braking: bool) -> tuple[np.ndarray, np.ndarray]:
            x, y, yaw, v = st[:, 0], st[:, 1], st[:, 2], st[:, 3]
            cy, sy = np.cos(yaw), np.sin(yaw)
            # 3 covering circles along body axis
            h_body = np.full(len(x), 10.0, dtype=float)
            for bx in BODY_CIRCLE_X:
                cx = x + bx * cy
                cy_w = y + bx * sy
                d = sdf.sample(cx, cy_w) - BODY_CIRCLE_R - pad_lat
                h_body = np.minimum(h_body, d)
            h_min = h_body
            if include_braking:
                # Forward or backward braking check along the curved arc + reaction tangent
                lead_offset = np.where(v >= 0.0, 0.5 * self.limits.length_m, -0.5 * self.limits.length_m)
                extra_kin = np.minimum(0.28, tube.extra_stop_m + tube.kin_brake_gain * (v * v))
                d_brake = (
                    np.abs(v) * (0.72 * self.limits.reaction_s)
                    + (v * v) / (2.0 * eff_decel)
                    + extra_kin
                )
                k_arc = st[:, 4]
                s_sign = np.sign(v)
                d_half = 0.5 * d_brake
                th_mid = k_arc * s_sign * d_half
                th_end = k_arc * s_sign * d_brake
                tx = x + lead_offset * cy + s_sign * d_brake * np.cos(yaw + 0.5 * th_end)
                ty = y + lead_offset * sy + s_sign * d_brake * np.sin(yaw + 0.5 * th_end)
                mx = x + lead_offset * cy + s_sign * d_half * np.cos(yaw + 0.5 * th_mid)
                my = y + lead_offset * sy + s_sign * d_half * np.sin(yaw + 0.5 * th_mid)
                # Short reaction-phase tangent lookahead prevents diving fast into blind bends
                d_react = s_sign * np.abs(v) * 0.30
                rx = x + (lead_offset + d_react) * cy
                ry = y + (lead_offset + d_react) * sy
                r_tip = 0.5 * self.limits.width_m + pad_lat
                d_tip = sdf.sample(tx, ty) - r_tip
                d_mid = sdf.sample(mx, my) - r_tip
                d_rct = sdf.sample(rx, ry) - r_tip
                h_min = np.minimum(h_body, np.minimum(d_rct, np.minimum(d_tip, d_mid)))
            return h_min, h_body

        # Decoupled baseline uses only instantaneous clearance with small 1 cm footprint margin
        if self.cfg.use_cbf_cost:
            h_prev, _ = _eval_clearance(states, include_braking=True)
        else:
            h_prev = None

        prev_v_cmd = np.full(self.cfg.num_samples, self.prev_cmd_vw[0], dtype=float)
        prev_k_cmd = np.full(
            self.cfg.num_samples,
            self.prev_cmd_vw[1] / self.prev_cmd_vw[0] if abs(self.prev_cmd_vw[0]) > 0.05 else 0.0,
            dtype=float,
        )

        # Shift forward: keep initial distance to goal for progress reward
        start_dist_goal = math.hypot(pose[0] - goal_pt[0], pose[1] - goal_pt[1])

        for t in range(H):
            u_t = U[:, t, :]
            states = predict_batch(states, u_t, dyn_est, dt=self.cfg.dt)
            x, y, yaw, v, kappa = states[:, 0], states[:, 1], states[:, 2], states[:, 3], states[:, 4]

            # Path tracking + heading alignment (respecting forward/reverse leg direction)
            d2, seg_idx = _closest_segment_dist_sq(x, y, seg_pts)
            ref_yaw = seg_yaw[np.minimum(seg_idx, len(seg_yaw) - 1)]
            if leg_gear < 0:
                ref_yaw = ref_yaw + math.pi
            yaw_err = _wrap_angle(yaw - ref_yaw)
            costs += self.cfg.w_track * d2 + self.cfg.w_heading * (yaw_err * yaw_err)

            # Encourage following the active leg gear & smooth cruising speed
            dist_goal = np.hypot(x - goal_pt[0], y - goal_pt[1])
            costs += self.cfg.w_progress * (dist_goal - start_dist_goal)
            v_des = leg_gear * np.minimum(v_ref_mag, np.maximum(0.10, dist_goal * 0.9))
            costs += self.cfg.w_speed_ref * (v - v_des) ** 2

            # Cusp hysteresis & anti-dither penalty
            v_cmd_t = u_t[:, 0]
            k_cmd_t = u_t[:, 1]
            wrong_gear = (v_cmd_t * leg_gear) < -0.02
            costs += self.cfg.w_switch * wrong_gear.astype(float)
            if t == 0 and hold_active:
                flip_now = (v_cmd_t * self.last_gear) < -0.02
                costs += 2.0 * self.cfg.w_switch * flip_now.astype(float)

            # Smoothness
            costs += self.cfg.w_dv * (v_cmd_t - prev_v_cmd) ** 2 + self.cfg.w_dk * (k_cmd_t - prev_k_cmd) ** 2
            prev_v_cmd = v_cmd_t
            prev_k_cmd = k_cmd_t

            # Bandwidth-coordinated wheel yaw rate penalty (accounts for RLS steering-gain UCB)
            k_ucb_scale = np.where(
                k_cmd_t >= 0.0,
                min(1.55, dyn_est.alpha_left + 1.5 * dyn_est.alpha_left_std),
                min(1.55, dyn_est.alpha_right + 1.5 * dyn_est.alpha_right_std),
            )
            yaw_pred = np.maximum(
                np.maximum(np.abs(v * kappa), np.abs(v_cmd_t * k_cmd_t * k_ucb_scale)),
                np.abs(v * k_cmd_t * k_ucb_scale),
            )
            yaw_excess = np.maximum(yaw_pred - yaw_cap, 0.0)
            costs += self.cfg.w_yaw * (yaw_excess * yaw_excess)

            # Obstacle / Swept-CBF cost
            if self.cfg.use_cbf_cost:
                h_now, h_body = _eval_clearance(states, include_braking=True)
                cbf_viol = np.maximum((1.0 - self.cfg.cbf_beta) * h_prev - h_now, 0.0)
                pen = np.maximum(-h_now, 0.0)
                costs += self.cfg.w_cbf * (cbf_viol * cbf_viol) + self.cfg.w_col_cbf * (pen * pen)
                # Extra strong penalty on actual instantaneous body collision
                costs += 2000.0 * np.maximum(-h_body, 0.0) ** 2
                h_prev = h_now
            else:
                # Standard MPPI CostCritic equivalent: instantaneous footprint only (small 1 cm margin)
                cy, sy = np.cos(yaw), np.sin(yaw)
                h_std = np.full(len(x), 10.0, dtype=float)
                for bx in BODY_CIRCLE_X:
                    d = sdf.sample(x + bx * cy, y + bx * sy) - BODY_CIRCLE_R - 0.01
                    h_std = np.minimum(h_std, d)
                pen_std = np.maximum(-h_std, 0.0)
                costs += self.cfg.w_col_std * (pen_std * pen_std) + 250.0 * (h_std < 0.0).astype(float)

        # Terminal goal bonus
        costs += 1.8 * self.cfg.w_progress * np.hypot(states[:, 0] - goal_pt[0], states[:, 1] - goal_pt[1])

        # Softmax importance weighting
        c_min = float(np.min(costs))
        weights = np.exp(-(costs - c_min) / max(self.cfg.temperature, 1e-4))
        w_sum = float(np.sum(weights))
        if not math.isfinite(w_sum) or w_sum < 1e-12:
            weights = np.zeros_like(costs)
            weights[int(np.argmin(costs))] = 1.0
        else:
            weights /= w_sum

        u_opt = np.tensordot(weights, U, axes=(0, 0))  # (H, 2)
        v_star, k_star = float(u_opt[0, 0]), float(u_opt[0, 1])

        # Prevent tiny dead-zone crawl dithering
        if abs(v_star) < 0.05:
            v_star = float(leg_gear) * 0.08 if start_dist_goal > self.cfg.stop_tol_m else 0.0

        # Shift warm-start sequence forward by 1 step
        self.u_seq[:-1] = u_opt[1:]
        self.u_seq[-1] = u_opt[-1]

        w_star = v_star * k_star
        if scan_points_body is not None:
            points_body = scan_points_body
        else:
            points_body = sdf.obstacle_points_in_body(pose, grid, reach_m=1.65)
        modified = False
        h_safe = math.inf

        if self.cfg.use_projection:
            v_cmd, w_cmd, modified, h_safe = project_safe_cmd(
                v_star, w_star, points_body, measured_vw, emitted_vw,
                dyn_est, tube, self.limits, yaw_margin=self.cfg.yaw_margin,
            )
            if modified:
                self.projected_count += 1
        elif self.cfg.baseline_heuristics:
            v_cmd, w_cmd = self._baseline_adapter_limit(v_star, w_star, points_body, self.cfg.dt)
        else:
            v_cmd, w_cmd = v_star, w_star

        k_cmd = (w_cmd / v_cmd) if abs(v_cmd) > 0.04 else 0.0
        if abs(v_cmd) > 0.05:
            new_gear = 1 if v_cmd > 0.0 else -1
            if new_gear != self.last_gear:
                self.last_gear = new_gear
                self.last_switch_t = now_s

        # Update delay-alignment queue & conformal execution history
        if not self._external_feedback:
            self.sysid.push_command(v_cmd, k_cmd)
        if self.cfg.use_conformal:
            self._exec_history.append((self.step_k, state0.copy(), float(v_cmd), float(k_cmd)))

        self.prev_cmd_vw = (v_cmd, w_cmd)
        self.step_k += 1

        info = {
            "v_star": v_star,
            "w_star": w_star,
            "modified": modified,
            "h_safe": h_safe if math.isfinite(h_safe) else 10.0,
            "alpha_left": dyn_est.alpha_left,
            "alpha_right": dyn_est.alpha_right,
            "bias_k": dyn_est.bias_k,
            "a_brake": dyn_est.a_brake,
            "gamma_v": dyn_est.gamma_v,
            "gamma_k": dyn_est.gamma_k,
            "pad_long_m": tube.pad_long_m,
            "pad_lat_m": tube.pad_lat_m,
            "alpha_t": tube.alpha_t,
            "conformal_cov": tube.empirical_coverage,
        }
        return v_cmd, w_cmd, info
