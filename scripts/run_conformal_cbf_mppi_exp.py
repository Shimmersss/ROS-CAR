"""Pure-Python closed-loop benchmark for Conformalized Swept-CBF Ackermann MPPI.

Tests the proposed Online Asymmetric SysID + Adaptive Conformal Envelope +
Swept-CBF Shielded MPPI against the repository's current reactive Ackermann
MPPI + velocity_adapter heuristics on a physically faithful mini_akm simulator
gated by the ACTUAL motion_guard/motion_guard/safety.py swept-envelope check.

NOTE: This is a pure-Python physics simulation, NOT ROS/Webots/real-car validation.
Outputs results and publication-quality figures to artifacts/conformal_cbf_exp/.
"""
from collections import deque
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import sys
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/navigation_bringup"))
sys.path.insert(0, str(ROOT / "ros2_ws/src/motion_guard"))

from motion_guard.safety import PathMotion, SafetyConfig, sweep_hit
from navigation_bringup.cbf_mppi_core import ConformalCBFMppiController, MPPIConfig, OccupancySDF
from navigation_bringup.online_sysid import DynamicsEstimate
from navigation_bringup.swept_cbf import ShieldLimits


OUT_DIR = ROOT / "artifacts/conformal_cbf_exp"
DT = 0.05  # 20 Hz control loop matching Nav2 MPPI


@dataclass
class PlantParams:
    alpha_left: float = 0.95        # -5% left turn (real mini_akm measurement)
    alpha_right: float = 1.19       # +19% right turn (real mini_akm measurement)
    bias_k: float = -0.02           # slight right drift
    gamma_k: float = 0.72           # steering responds faster than speed
    gamma_v: float = 0.30           # slower longitudinal response
    a_brake: float = 0.36           # real coasting deceleration (~0.26 m from 0.5 m/s)
    cmd_delay_steps: int = 1        # actuation lag (50 ms)
    pose_delay_steps: int = 1       # POSE_DELAY_S = 0.05 s (bridge.py)
    scan_delay_steps: int = 2       # SCAN_DELAY_S = 0.115 s (bridge.py)
    odom_v_noise: float = 0.004
    odom_w_noise: float = 0.012
    pose_xy_noise: float = 0.003
    pose_yaw_noise: float = 0.004


class MiniAkmPlant:
    """Physically faithful mini_akm plant with delays, asymmetry, and bandwidth mismatch."""

    def __init__(self, params: PlantParams, start_pose: tuple[float, float, float], seed: int = 0):
        self.params = params
        self.rng = np.random.default_rng(seed)
        self.x, self.y, self.yaw = map(float, start_pose)
        self.v = 0.0
        self.kappa = 0.0
        self.cmd_queue: deque[tuple[float, float]] = deque(
            [(0.0, 0.0)] * max(1, params.cmd_delay_steps + 1), maxlen=max(1, params.cmd_delay_steps + 1)
        )
        self.pose_queue: deque[tuple[float, float, float]] = deque(
            [start_pose] * max(1, params.pose_delay_steps + 1), maxlen=max(1, params.pose_delay_steps + 1)
        )
        self.odom_queue: deque[tuple[float, float]] = deque(
            [(0.0, 0.0)] * max(1, params.pose_delay_steps + 1), maxlen=max(1, params.pose_delay_steps + 1)
        )
        self.scan_pose_queue: deque[tuple[float, float, float]] = deque(
            [start_pose] * max(1, params.scan_delay_steps + 1), maxlen=max(1, params.scan_delay_steps + 1)
        )

    def step(self, v_cmd: float, w_cmd: float) -> None:
        self.cmd_queue.append((float(v_cmd), float(w_cmd)))
        v_d, w_d = self.cmd_queue.popleft()
        p = self.params
        if abs(v_d) > 0.03:
            k_d = max(-1.0 / 0.28, min(1.0 / 0.28, w_d / v_d))
            gain = p.alpha_left if k_d >= 0.0 else p.alpha_right
            k_target = max(-1.0 / 0.28, min(1.0 / 0.28, gain * k_d + p.bias_k))
            k_next = self.kappa + p.gamma_k * (k_target - self.kappa)
        else:
            # Zero velocity command: front steering servo holds its physical angle during coasting
            k_next = self.kappa

        dv_fo = p.gamma_v * (v_d - self.v)
        braking = (self.v * v_d <= 0.0) or (abs(v_d) < abs(self.v))
        if braking:
            max_dv = p.a_brake * DT
            dv = math.copysign(min(abs(dv_fo), max_dv), v_d - self.v)
        else:
            dv = dv_fo
        v_next = self.v + dv

        v_mid = 0.5 * (self.v + v_next)
        k_mid = 0.5 * (self.kappa + k_next)
        ds = v_mid * DT
        dtheta = ds * k_mid
        half_t = 0.5 * dtheta
        chord = ds * float(np.sinc(dtheta / (2.0 * math.pi)))
        self.x += chord * math.cos(self.yaw + half_t)
        self.y += chord * math.sin(self.yaw + half_t)
        self.yaw = math.remainder(self.yaw + dtheta, math.tau)
        self.v = v_next
        self.kappa = k_next

        self.pose_queue.append((
            self.x + float(self.rng.normal(0.0, p.pose_xy_noise)),
            self.y + float(self.rng.normal(0.0, p.pose_xy_noise)),
            math.remainder(self.yaw + float(self.rng.normal(0.0, p.pose_yaw_noise)), math.tau),
        ))
        w_true = self.v * self.kappa
        self.odom_queue.append((
            self.v + float(self.rng.normal(0.0, p.odom_v_noise)),
            w_true + float(self.rng.normal(0.0, p.odom_w_noise)),
        ))
        self.scan_pose_queue.append((self.x, self.y, self.yaw))

    def delayed_pose(self) -> tuple[float, float, float]:
        return self.pose_queue[0]

    def delayed_odom(self) -> tuple[float, float]:
        return self.odom_queue[0]

    def true_pose(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.yaw)

    def true_vw(self) -> tuple[float, float]:
        return (self.v, self.v * self.kappa)


class MotionGuardGate:
    """Invokes the actual repository motion_guard.safety.sweep_hit as the final hardware gate."""

    def __init__(self, safety_cfg: SafetyConfig, rear_axle_x_m: float = -0.07):
        self.cfg = safety_cfg
        self.rear_axle_x_m = rear_axle_x_m
        # DRIVER_HOLD_S = 0.5 s at 20 Hz -> 10 emitted command slots
        self.emitted: deque[tuple[float, float]] = deque(maxlen=10)
        self.prev_blocked = False
        self.hard_stops = 0
        self.held_steps = 0

    def filter(
        self,
        v_req: float,
        w_req: float,
        measured_vw: tuple[float, float],
        points_body: np.ndarray,
    ) -> tuple[float, float, str]:
        reason = "clear"
        blocked = False

        if not (math.isfinite(v_req) and math.isfinite(w_req)):
            blocked, reason = True, "invalid_velocity_request"
        elif (
            v_req > self.cfg.max_linear_mps
            or v_req < -self.cfg.max_reverse_mps
            or abs(w_req) > self.cfg.max_angular_rps
        ):
            blocked, reason = True, "invalid_velocity_request"
        elif abs(measured_vw[1]) > self.cfg.max_angular_rps:
            blocked, reason = True, "wheel_feedback_outside_clearance_model"
        else:
            path_motion = PathMotion.build(
                v_req, w_req, measured_vw, tuple(self.emitted), self.rear_axle_x_m
            )
            if sweep_hit(points_body, path_motion.committed, self.cfg, self.rear_axle_x_m):
                blocked, reason = True, "obstacle_in_stopping_envelope"
            elif sweep_hit(points_body, path_motion.requested, self.cfg, self.rear_axle_x_m):
                blocked, reason = True, "requested_direction_blocked"

        if blocked:
            v_out, w_out = 0.0, 0.0
            self.held_steps += 1
            if not self.prev_blocked:
                self.hard_stops += 1
        else:
            v_out, w_out = v_req, w_req

        self.prev_blocked = blocked
        self.emitted.append((v_out, w_out))
        return v_out, w_out, reason


def body_collides(
    pose: tuple[float, float, float],
    grid: np.ndarray,
    res: float,
    ox: float,
    oy: float,
    length_m: float = 0.34,
    width_m: float = 0.22,
) -> tuple[bool, float]:
    """Exact ground-truth rectangular body collision check and minimum clearance."""
    px, py, pyaw = pose
    hx, hy = 0.5 * length_m, 0.5 * width_m
    h, w = grid.shape
    c0 = max(0, int(math.floor((px - 0.8 - ox) / res)))
    c1 = min(w - 1, int(math.floor((px + 0.8 - ox) / res)))
    r0 = max(0, int(math.floor((py - 0.8 - oy) / res)))
    r1 = min(h - 1, int(math.floor((py + 0.8 - oy) / res)))
    sub = grid[r0:r1 + 1, c0:c1 + 1]
    rows, cols = np.nonzero(sub >= 100)
    if len(rows) == 0:
        return False, 10.0
    dx = ox + (cols + c0 + 0.5) * res - px
    dy = oy + (rows + r0 + 0.5) * res - py
    c, s = math.cos(pyaw), math.sin(pyaw)
    bx = c * dx + s * dy
    by = -s * dx + c * dy
    qx = np.abs(bx) - (hx + 0.5 * res)
    qy = np.abs(by) - (hy + 0.5 * res)
    sd = np.hypot(np.maximum(qx, 0.0), np.maximum(qy, 0.0)) + np.minimum(np.maximum(qx, qy), 0.0)
    min_d = float(np.min(sd))
    return min_d < 0.0, min_d


@dataclass
class Scenario:
    name: str
    grid: np.ndarray
    resolution: float
    origin_x: float
    origin_y: float
    start_pose: tuple[float, float, float]
    legs: list[tuple[np.ndarray, int]]  # list of (waypoints (M,2), gear +1/-1)
    max_time_s: float = 35.0
    dynamic_trigger_x: float | None = None
    shift_time_s: float | None = None


def _make_grid(x_min: float, x_max: float, y_min: float, y_max: float, res: float = 0.05):
    w = int(round((x_max - x_min) / res))
    h = int(round((y_max - y_min) / res))
    xs = x_min + (np.arange(w) + 0.5) * res
    ys = y_min + (np.arange(h) + 0.5) * res
    XX, YY = np.meshgrid(xs, ys)
    return XX, YY, np.zeros((h, w), dtype=np.int8), res, x_min, y_min


def make_narrow_s_corridor() -> Scenario:
    """Narrow S-bend corridor (~1.10 m wide) testing asymmetric turning & braking harmony."""
    XX, YY, grid, res, ox, oy = _make_grid(-0.8, 7.6, -2.0, 2.6, 0.05)

    def centerline_y(x: np.ndarray) -> np.ndarray:
        u = np.clip((x - 0.8) / 4.8, 0.0, 1.0)
        return 0.65 * (0.5 - 0.5 * np.cos(2.0 * math.pi * u))

    yc = centerline_y(XX)
    half_w = 0.54
    grid[np.abs(YY - yc) > half_w] = 100
    grid[(XX < -0.3) | (XX > 7.1)] = 100

    xs_path = np.linspace(0.2, 6.4, 120)
    ys_path = centerline_y(xs_path)
    pts = np.column_stack((xs_path, ys_path))
    return Scenario(
        name="narrow_s_corridor",
        grid=grid,
        resolution=res,
        origin_x=ox,
        origin_y=oy,
        start_pose=(0.2, 0.0, 0.0),
        legs=[(pts, 1)],
        max_time_s=35.0,
    )


def _arc_points(x0: float, y0: float, yaw0: float, gear: int, radius: float, turn_sign: int, angle: float, n: int = 24):
    """Exact rear-axle arc polyline matching mini_akm kinematics."""
    ds = np.linspace(0.0, angle * radius, n) * gear
    k = turn_sign / radius
    th = ds * k
    xs = x0 + ds * np.sinc(th / math.pi) * math.cos(yaw0) - ds * np.sinc(th / (2.0 * math.pi)) * np.sin(0.5 * th) * math.sin(yaw0)
    ys = y0 + ds * np.sinc(th / math.pi) * math.sin(yaw0) + ds * np.sinc(th / (2.0 * math.pi)) * np.sin(0.5 * th) * math.cos(yaw0)
    yaw_end = yaw0 + th[-1]
    return np.column_stack((xs, ys)), (float(xs[-1]), float(ys[-1]), float(yaw_end))


def make_tight_uturn_cusp() -> Scenario:
    """Narrow dead-end hallway requiring a 3-point forward-reverse-forward U-turn."""
    XX, YY, grid, res, ox, oy = _make_grid(-0.8, 3.2, -1.4, 1.4, 0.05)
    # Hallway walls: x in [-0.4, 2.75], y in [-0.95, 0.95] (1.90 m wide dead-end box)
    grid[(XX < -0.4) | (XX > 2.75) | (YY < -0.95) | (YY > 0.95)] = 100

    p0 = (0.35, -0.05, 0.0)
    # Leg 1: forward straight + left arc
    straight1 = np.column_stack((np.linspace(0.35, 1.15, 16), np.full(16, -0.05)))
    arc1, p1 = _arc_points(1.15, -0.05, 0.0, +1, 0.62, +1, 1.05, 22)
    leg1 = np.vstack((straight1, arc1[1:]))
    # Leg 2: reverse right arc (yaw increases from 1.05 -> 2.15 rad, clears bottom wall!)
    leg2, p2 = _arc_points(p1[0], p1[1], p1[2], -1, 0.62, -1, 1.10, 24)
    # Leg 3: forward left arc to yaw=pi + straight exit
    angle_left = math.pi - p2[2]
    arc3, p3 = _arc_points(p2[0], p2[1], p2[2], +1, 0.62, +1, angle_left, 22)
    straight3 = np.column_stack((np.linspace(p3[0], 0.15, 22), np.full(22, p3[1])))
    leg3 = np.vstack((arc3, straight3[1:]))

    return Scenario(
        name="tight_uturn_cusp",
        grid=grid,
        resolution=res,
        origin_x=ox,
        origin_y=oy,
        start_pose=p0,
        legs=[(leg1, +1), (leg2, -1), (leg3, +1)],
        max_time_s=45.0,
    )


def make_dynamic_stepin() -> Scenario:
    """Corridor where an unexpected foam board / pedestrian blocks ahead at cruise speed."""
    XX, YY, grid, res, ox, oy = _make_grid(-0.6, 6.4, -1.2, 1.2, 0.05)
    grid[(XX < -0.2) | (XX > 5.9) | (YY < -0.78) | (YY > 0.78)] = 100
    xs = np.linspace(0.2, 5.1, 100)
    pts = np.column_stack((xs, np.zeros_like(xs)))
    return Scenario(
        name="dynamic_stepin",
        grid=grid,
        resolution=res,
        origin_x=ox,
        origin_y=oy,
        start_pose=(0.2, 0.0, 0.0),
        legs=[(pts, 1)],
        max_time_s=35.0,
        dynamic_trigger_x=1.60,
    )


def make_sim2real_shift() -> Scenario:
    """Curved narrow corridor with severe mid-run asymmetry + braking drop shift."""
    XX, YY, grid, res, ox, oy = _make_grid(-0.8, 9.6, -2.2, 2.6, 0.05)

    def centerline_y(x: np.ndarray) -> np.ndarray:
        u = np.clip((x - 0.8) / 7.2, 0.0, 1.0)
        return 0.62 * np.sin(2.5 * math.pi * u)

    yc = centerline_y(XX)
    grid[np.abs(YY - yc) > 0.56] = 100
    grid[(XX < -0.3) | (XX > 9.2)] = 100

    xs_path = np.linspace(0.2, 8.0, 160)
    ys_path = centerline_y(xs_path)
    pts = np.column_stack((xs_path, ys_path))
    return Scenario(
        name="sim2real_shift",
        grid=grid,
        resolution=res,
        origin_x=ox,
        origin_y=oy,
        start_pose=(0.2, 0.0, 0.0),
        legs=[(pts, 1)],
        max_time_s=45.0,
        shift_time_s=5.5,
    )


def inject_stepin_obstacle(scn: Scenario, car_x: float) -> tuple[np.ndarray, list[tuple[np.ndarray, int]]]:
    """Place a 0.36 m x 0.36 m obstacle 1.40 m ahead and return updated bypass path."""
    grid = scn.grid.copy()
    h, w = grid.shape
    xs = scn.origin_x + (np.arange(w) + 0.5) * scn.resolution
    ys = scn.origin_y + (np.arange(h) + 0.5) * scn.resolution
    XX, YY = np.meshgrid(xs, ys)
    ox_c = car_x + 1.40
    oy_c = -0.10
    grid[(np.abs(XX - ox_c) <= 0.18) & (np.abs(YY - oy_c) <= 0.18)] = 100

    # Smooth bypass around obstacle toward upper side (y = +0.42 m)
    xp = np.linspace(max(0.2, car_x - 0.1), 5.1, 100)
    yp = 0.42 * np.exp(-((xp - ox_c) / 0.85) ** 2)
    return grid, [(np.column_stack((xp, yp)), 1)]


def run_single(scenario_fn, method_name: str, cfg_overrides: dict, seed: int, keep_trace: bool = False) -> dict:
    scn = scenario_fn()
    grid = scn.grid.copy()
    legs = scn.legs
    sdf = OccupancySDF(grid, scn.resolution, scn.origin_x, scn.origin_y)

    # Same safety profile as scripts/field_sim/start.sh
    safety_cfg = SafetyConfig(
        length_m=0.34, width_m=0.22, margin_m=0.03,
        max_linear_mps=0.52, max_reverse_mps=0.32, max_angular_rps=0.84,
        reaction_s=1.35, deceleration_mps2=0.30,
        scan_timeout_s=0.5, request_timeout_s=0.2, target_timeout_s=0.5,
        sampling_margin_m=0.02, allow_infinite_clear=True,
    )
    limits = ShieldLimits(
        length_m=0.34, width_m=0.22, margin_m=0.03, rear_axle_x_m=-0.07,
        reaction_s=1.35, deceleration_mps2=0.30,
        max_linear_mps=0.50, max_reverse_mps=0.30, max_angular_rps=0.84,
        min_turn_radius_m=0.35,
    )
    nominal_dyn = DynamicsEstimate(
        alpha_left=1.0, alpha_right=1.0, bias_k=0.0,
        gamma_k=0.65, gamma_v=0.30, a_brake=0.30, delay_steps=2,
    )
    cfg = MPPIConfig(seed=seed, **cfg_overrides)
    ctrl = ConformalCBFMppiController(cfg, limits, nominal_dyn=nominal_dyn)
    ctrl._external_feedback = True
    plant = MiniAkmPlant(PlantParams(), scn.start_pose, seed=seed + 100)
    guard = MotionGuardGate(safety_cfg, rear_axle_x_m=-0.07)

    leg_idx = 0
    stepin_done = False
    shift_done = False
    max_steps = int(round(scn.max_time_s / DT))

    prev_v = 0.0
    prev_a = 0.0
    jerks = []
    turn_vs = []
    solve_ms = []
    contacts = 0
    min_clr = 10.0
    stopped_steps = 0
    gear_changes = 0
    last_gear = 0
    reached = False
    trace = {"t": [], "x": [], "y": [], "yaw": [], "v": [], "w": [], "guard": [],
             "alpha_r": [], "alpha_l": [], "a_brake": [], "pad_lat": [], "pad_long": [],
             "cov": [], "h_safe": [], "true_alpha_r": [], "true_alpha_l": [], "true_a_brake": []} if keep_trace else None

    goal_final = legs[-1][0][-1]

    for k in range(max_steps):
        now_s = k * DT
        true_pose = plant.true_pose()

        # Dynamic events
        if scn.dynamic_trigger_x is not None and not stepin_done and true_pose[0] >= scn.dynamic_trigger_x:
            grid, legs = inject_stepin_obstacle(scn, true_pose[0])
            sdf.update_grid(grid)
            leg_idx = 0
            stepin_done = True

        if scn.shift_time_s is not None and not shift_done and now_s >= scn.shift_time_s:
            plant.params.alpha_right = 1.35
            plant.params.alpha_left = 0.85
            plant.params.bias_k = -0.05
            plant.params.a_brake = 0.18
            shift_done = True

        # Active leg transition (supports 3-point cusp maneuver + Reeds-Shepp sideways-miss crossing)
        seg_pts, seg_gear = legs[leg_idx]
        d_seg_end = math.hypot(true_pose[0] - seg_pts[-1, 0], true_pose[1] - seg_pts[-1, 1])
        crossed_cusp = False
        if leg_idx < len(legs) - 1 and d_seg_end <= 0.34 and len(seg_pts) >= 2:
            tx = float(seg_pts[-1, 0] - seg_pts[-2, 0])
            ty = float(seg_pts[-1, 1] - seg_pts[-2, 1])
            norm_t = math.hypot(tx, ty)
            if norm_t > 1e-6:
                along = ((true_pose[0] - float(seg_pts[-1, 0])) * tx + (true_pose[1] - float(seg_pts[-1, 1])) * ty) / norm_t
                crossed_cusp = along >= -0.03
        if leg_idx < len(legs) - 1 and (d_seg_end <= 0.22 or crossed_cusp):
            leg_idx += 1
            seg_pts, seg_gear = legs[leg_idx]
            ctrl.u_seq[:] = 0.0
            ctrl._pinned_ticks = 0
            ctrl._escape_phase = 0
        elif leg_idx == len(legs) - 1 and math.hypot(true_pose[0] - goal_final[0], true_pose[1] - goal_final[1]) <= 0.16:
            reached = True
            break

        # Controller reads delayed pose & delayed odom (realistic Sim-to-Real latencies)
        pose_obs = plant.delayed_pose()
        odom_obs = plant.delayed_odom()

        t0 = time.perf_counter()
        v_req, w_req, info = ctrl.step(
            pose_obs, odom_obs, list(guard.emitted), sdf, grid, seg_pts, seg_gear, now_s
        )
        solve_ms.append((time.perf_counter() - t0) * 1000.0)

        # Independent hardware safety gate checks against delayed scan (scan_pose_queue[0])
        scan_pose = plant.scan_pose_queue[0]
        scan_pts_body = sdf.obstacle_points_in_body(scan_pose, grid, reach_m=1.65)
        v_out, w_out, reason = guard.filter(v_req, w_req, odom_obs, scan_pts_body)
        # SysID observes the actual command sent to chassis (/cmd_vel after guard)
        ctrl.record_executed(v_out, w_out)

        plant.step(v_out, w_out)

        # Ground-truth collision & metrics
        hit, clr = body_collides(plant.true_pose(), grid, scn.resolution, scn.origin_x, scn.origin_y)
        if hit:
            contacts += 1
        if clr < min_clr:
            min_clr = clr

        v_true, w_true = plant.true_vw()
        acc = (v_true - prev_v) / DT
        jerk = (acc - prev_a) / DT
        if k >= 2:
            jerks.append(jerk)
        prev_v, prev_a = v_true, acc

        if abs(v_true) < 0.02:
            stopped_steps += 1
        if abs(v_true) > 0.05 and abs(w_true / v_true) > 0.5:
            turn_vs.append(abs(v_true))
        if abs(v_true) > 0.04:
            g = 1 if v_true > 0 else -1
            if last_gear != 0 and g != last_gear:
                gear_changes += 1
            last_gear = g

        if keep_trace:
            trace["t"].append(now_s)
            trace["x"].append(plant.x)
            trace["y"].append(plant.y)
            trace["yaw"].append(plant.yaw)
            trace["v"].append(v_true)
            trace["w"].append(w_true)
            trace["guard"].append(1 if reason != "clear" else 0)
            trace["alpha_r"].append(info["alpha_right"])
            trace["alpha_l"].append(info["alpha_left"])
            trace["a_brake"].append(info["a_brake"])
            trace["pad_lat"].append(info["pad_lat_m"])
            trace["pad_long"].append(info["pad_long_m"])
            trace["cov"].append(info["conformal_cov"])
            trace["h_safe"].append(info["h_safe"])
            trace["true_alpha_r"].append(plant.params.alpha_right)
            trace["true_alpha_l"].append(plant.params.alpha_left)
            trace["true_a_brake"].append(plant.params.a_brake)

    elapsed_s = (k + 1) * DT
    res = {
        "scenario": scn.name,
        "method": method_name,
        "seed": seed,
        "reached": bool(reached),
        "time_s": round(elapsed_s, 2),
        "contacts": int(contacts),
        "min_clearance_m": round(min_clr, 3),
        "guard_stops": int(guard.hard_stops),
        "guard_held_s": round(guard.held_steps * DT, 2),
        "stopped_s": round(stopped_steps * DT, 2),
        "jerk_rms": round(float(np.sqrt(np.mean(np.square(jerks)))) if jerks else 0.0, 3),
        "gear_changes": int(gear_changes),
        "mean_turn_v": round(float(np.mean(turn_vs)) if turn_vs else 0.0, 3),
        "projected_steps": int(ctrl.projected_count),
        "conformal_cov": round(float(ctrl.conformal.tube.empirical_coverage), 3),
        "solve_ms_mean": round(float(np.mean(solve_ms)), 2),
        "solve_ms_p95": round(float(np.percentile(solve_ms, 95)), 2),
        "final_alpha_r": round(ctrl.sysid.estimate().alpha_right, 3),
        "final_alpha_l": round(ctrl.sysid.estimate().alpha_left, 3),
        "final_a_brake": round(ctrl.sysid.estimate().a_brake, 3),
    }
    if keep_trace:
        res["trace"] = trace
        res["grid_meta"] = {
            "grid": grid,
            "res": scn.resolution,
            "ox": scn.origin_x,
            "oy": scn.origin_y,
            "goal": goal_final.tolist(),
        }
    return res


def plot_fig1(traces_s: dict, traces_dyn: dict) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(13, 8.2))
    colors = {
        "Baseline_Reactive": "#c0392b",
        "Ablation_NoSysID": "#e67e22",
        "Ablation_NoCBF": "#2980b9",
        "Full_Conformal_CBF": "#16a085",
    }
    labels = {
        "Baseline_Reactive": "Baseline (Reactive MPPI + Guard)",
        "Ablation_NoSysID": "No SysID/Conformal",
        "Ablation_NoCBF": "No CBF Guidance",
        "Full_Conformal_CBF": "Full (SysID+ACI+Swept-CBF)",
    }

    for col, (title, traces) in enumerate((
        ("Narrow S-Corridor", traces_s),
        ("Dynamic Obstacle Step-In", traces_dyn),
    )):
        ax_map = axes[0, col]
        any_res = next(iter(traces.values()))
        gm = any_res["grid_meta"]
        g = gm["grid"]
        extent = [gm["ox"], gm["ox"] + g.shape[1] * gm["res"], gm["oy"], gm["oy"] + g.shape[0] * gm["res"]]
        ax_map.imshow(g >= 100, origin="lower", extent=extent, cmap="Greys", alpha=0.55, vmin=0, vmax=1)
        for m, res in traces.items():
            tr = res["trace"]
            lw = 2.4 if m == "Full_Conformal_CBF" else 1.5
            ls = "-" if m in ("Full_Conformal_CBF", "Baseline_Reactive") else "--"
            ax_map.plot(tr["x"], tr["y"], color=colors[m], lw=lw, ls=ls, label=labels[m])
        ax_map.scatter([gm["goal"][0]], [gm["goal"][1]], marker="*", s=160, c="gold", edgecolors="k", zorder=6, label="Goal")
        ax_map.set_title(f"{title} — Trajectories", fontsize=11, fontweight="bold")
        ax_map.set_xlabel("x (m)")
        ax_map.set_ylabel("y (m)")
        ax_map.set_aspect("equal", adjustable="box")
        if col == 0:
            ax_map.legend(loc="upper left", fontsize=7.5, framealpha=0.9)

        ax_v = axes[1, col]
        for m, res in traces.items():
            tr = res["trace"]
            lw = 2.2 if m == "Full_Conformal_CBF" else 1.3
            ax_v.plot(tr["t"], tr["v"], color=colors[m], lw=lw, label=labels[m])
            # Mark guard hard stops on baseline & full
            if m in ("Baseline_Reactive", "Full_Conformal_CBF"):
                gt = [t for t, fl in zip(tr["t"], tr["guard"]) if fl]
                gv = [v for v, fl in zip(tr["v"], tr["guard"]) if fl]
                if gt:
                    ax_v.scatter(gt, gv, color=colors[m], s=14, marker="x", alpha=0.7)
        ax_v.axhline(0.0, color="gray", lw=0.8, ls=":")
        ax_v.set_title(f"{title} — Linear Velocity (× = Guard Hard Stop)", fontsize=11, fontweight="bold")
        ax_v.set_xlabel("time (s)")
        ax_v.set_ylabel("v (m/s)")
        ax_v.set_ylim(-0.15, 0.56)
        ax_v.grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(OUT_DIR / "fig1_narrow_corridor_comparison.png", dpi=150)
    plt.close(fig)


def plot_fig2(res_shift: dict) -> None:
    tr = res_shift["trace"]
    t = tr["t"]
    fig, axes = plt.subplots(3, 1, figsize=(10.5, 8.2), sharex=True)

    axes[0].plot(t, tr["alpha_r"], color="#e74c3c", lw=2.0, label=r"Estimated $\hat{\alpha}_{\mathrm{right}}$")
    axes[0].plot(t, tr["true_alpha_r"], color="#e74c3c", lw=1.4, ls="--", label=r"True $\alpha_{\mathrm{right}}$")
    axes[0].plot(t, tr["alpha_l"], color="#2980b9", lw=2.0, label=r"Estimated $\hat{\alpha}_{\mathrm{left}}$")
    axes[0].plot(t, tr["true_alpha_l"], color="#2980b9", lw=1.4, ls="--", label=r"True $\alpha_{\mathrm{left}}$")
    axes[0].axvline(5.5, color="k", ls=":", lw=1.4, label="Mid-run Sim-to-Real Shift (t=5.5 s)")
    axes[0].set_ylabel("Steering Gain")
    axes[0].set_title("Online Asymmetric SysID & Adaptive Conformal Envelope Under Mid-Run Shift", fontsize=12, fontweight="bold")
    axes[0].legend(loc="best", ncol=3, fontsize=8.5)
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(t, tr["a_brake"], color="#8e44ad", lw=2.0, label=r"Estimated $\hat{a}_{\mathrm{brake}}$")
    axes[1].plot(t, tr["true_a_brake"], color="#8e44ad", lw=1.4, ls="--", label=r"True $a_{\mathrm{brake}}$")
    axes[1].axvline(5.5, color="k", ls=":", lw=1.4)
    axes[1].set_ylabel("Decel (m/s²)")
    axes[1].legend(loc="best", fontsize=9)
    axes[1].grid(True, alpha=0.3)

    axes[2].plot(t, tr["pad_long"], color="#16a085", lw=2.0, label="ACI Long. Pad (m)")
    axes[2].plot(t, tr["pad_lat"], color="#f39c12", lw=2.0, label="ACI Lat. Pad (m)")
    axes[2].axvline(5.5, color="k", ls=":", lw=1.4)
    ax2 = axes[2].twinx()
    ax2.plot(t, tr["cov"], color="#2c3e50", lw=1.6, ls="-.", label="Cumulative Coverage")
    ax2.axhline(0.95, color="#2c3e50", lw=1.0, ls=":")
    ax2.set_ylabel("Empirical Coverage")
    ax2.set_ylim(0.5, 1.03)
    axes[2].set_ylabel("Dynamic Pad (m)")
    axes[2].set_xlabel("time (s)")
    lines1, lab1 = axes[2].get_legend_handles_labels()
    lines2, lab2 = ax2.get_legend_handles_labels()
    axes[2].legend(lines1 + lines2, lab1 + lab2, loc="lower left", ncol=2, fontsize=8.5)
    axes[2].grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(OUT_DIR / "fig2_sysid_conformal_shift.png", dpi=150)
    plt.close(fig)


def plot_fig3(summary: list[dict]) -> None:
    scenarios = ["narrow_s_corridor", "tight_uturn_cusp", "dynamic_stepin", "sim2real_shift"]
    methods = ["Baseline_Reactive", "Ablation_NoSysID", "Ablation_NoCBF", "Full_Conformal_CBF"]
    colors = ["#c0392b", "#e67e22", "#2980b9", "#16a085"]
    short = {"Baseline_Reactive": "Baseline", "Ablation_NoSysID": "No SysID/ACI",
             "Ablation_NoCBF": "No CBF", "Full_Conformal_CBF": "Full (Ours)"}

    metrics = [
        ("time_s", "Completion Time (s)"),
        ("guard_held_s", "Guard Hard-Stop Time (s)"),
        ("jerk_rms", "Linear Jerk RMS (m/s³)"),
        ("guard_stops", "Guard Stop Events (#)"),
    ]
    fig, axes = plt.subplots(2, 2, figsize=(12.5, 7.6))
    x = np.arange(len(scenarios))
    bw = 0.20

    for ax, (key, ylabel) in zip(axes.flat, metrics):
        for i, m in enumerate(methods):
            vals = []
            for s in scenarios:
                rows = [r[key] for r in summary if r["scenario"] == s and r["method"] == m]
                vals.append(float(np.mean(rows)) if rows else 0.0)
            ax.bar(x + (i - 1.5) * bw, vals, width=bw, color=colors[i], label=short[m])
        ax.set_xticks(x)
        ax.set_xticklabels(["S-Corridor", "U-Turn Cusp", "Dyn Step-In", "Sim2Real Shift"], fontsize=9)
        ax.set_ylabel(ylabel, fontsize=9.5)
        ax.grid(True, axis="y", alpha=0.3)

    axes[0, 0].legend(loc="best", ncol=2, fontsize=8.5)
    fig.suptitle("Closed-Loop Benchmark & Ablation (Mean over 3 Seeds)", fontsize=13, fontweight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(OUT_DIR / "fig3_ablation_metrics.png", dpi=150)
    plt.close(fig)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    scenarios = [
        make_narrow_s_corridor,
        make_tight_uturn_cusp,
        make_dynamic_stepin,
        make_sim2real_shift,
    ]
    methods = {
        "Baseline_Reactive": dict(
            use_sysid=False, use_conformal=False, use_cbf_cost=False,
            use_projection=False, baseline_heuristics=True,
        ),
        "Ablation_NoSysID": dict(
            use_sysid=False, use_conformal=False, use_cbf_cost=True,
            use_projection=True, baseline_heuristics=False,
        ),
        "Ablation_NoCBF": dict(
            use_sysid=True, use_conformal=True, use_cbf_cost=False,
            use_projection=True, baseline_heuristics=False,
        ),
        "Full_Conformal_CBF": dict(
            use_sysid=True, use_conformal=True, use_cbf_cost=True,
            use_projection=True, baseline_heuristics=False,
        ),
    }

    seeds = (0, 1, 2)
    results = []
    traces_s = {}
    traces_dyn = {}
    trace_shift_full = None

    print(f"Running {len(scenarios) * len(methods) * len(seeds)} closed-loop trials...", flush=True)
    t_start = time.perf_counter()
    for scn_fn in scenarios:
        for m_name, m_cfg in methods.items():
            for seed in seeds:
                keep = (seed == 0) and (
                    scn_fn in (make_narrow_s_corridor, make_dynamic_stepin)
                    or (scn_fn is make_sim2real_shift and m_name == "Full_Conformal_CBF")
                )
                r = run_single(scn_fn, m_name, m_cfg, seed, keep_trace=keep)
                if keep:
                    if scn_fn is make_narrow_s_corridor:
                        traces_s[m_name] = r
                    elif scn_fn is make_dynamic_stepin:
                        traces_dyn[m_name] = r
                    elif scn_fn is make_sim2real_shift and m_name == "Full_Conformal_CBF":
                        trace_shift_full = r
                row = {k: v for k, v in r.items() if k not in ("trace", "grid_meta")}
                results.append(row)
                print(
                    f"  {row['scenario']:18s} | {row['method']:18s} | s={seed} "
                    f"| reach={int(row['reached'])} t={row['time_s']:5.1f}s hit={row['contacts']:2d} "
                    f"gStop={row['guard_stops']:2d} gHeld={row['guard_held_s']:4.1f}s "
                    f"jerk={row['jerk_rms']:5.2f} gear={row['gear_changes']} "
                    f"cov={row['conformal_cov']:.2f} ms={row['solve_ms_mean']:.1f}",
                    flush=True,
                )

    print(f"Done in {time.perf_counter() - t_start:.1f} s.", flush=True)
    (OUT_DIR / "results.json").write_text(json.dumps(results, indent=2), encoding="utf-8")

    # Build markdown summary table
    lines = [
        "| Scenario | Method | Reach | Coll. | Time (s) | Guard Stops | Held (s) | Jerk RMS | Gear Chg | Turn v | Cov | Solve (ms) |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for scn_fn in scenarios:
        s_name = scn_fn().name
        for m_name in methods:
            rows = [r for r in results if r["scenario"] == s_name and r["method"] == m_name]
            lines.append(
                f"| {s_name} | {m_name} | {sum(r['reached'] for r in rows)}/{len(rows)} "
                f"| {sum(r['contacts'] for r in rows)} "
                f"| {np.mean([r['time_s'] for r in rows]):.2f} "
                f"| {np.mean([r['guard_stops'] for r in rows]):.1f} "
                f"| {np.mean([r['guard_held_s'] for r in rows]):.2f} "
                f"| {np.mean([r['jerk_rms'] for r in rows]):.2f} "
                f"| {np.mean([r['gear_changes'] for r in rows]):.1f} "
                f"| {np.mean([r['mean_turn_v'] for r in rows]):.2f} "
                f"| {np.mean([r['conformal_cov'] for r in rows]):.2f} "
                f"| {np.mean([r['solve_ms_mean'] for r in rows]):.1f} |"
            )
    table = "\n".join(lines) + "\n"
    (OUT_DIR / "summary_table.md").write_text(table, encoding="utf-8")
    print("\n" + table, flush=True)

    plot_fig1(traces_s, traces_dyn)
    if trace_shift_full is not None:
        plot_fig2(trace_shift_full)
    plot_fig3(results)
    print(f"Saved figures and tables to {OUT_DIR}", flush=True)


if __name__ == "__main__":
    main()
