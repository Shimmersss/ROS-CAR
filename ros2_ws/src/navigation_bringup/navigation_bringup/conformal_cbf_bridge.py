"""ROS 2 bridge connecting Online SysID + ACI Conformal Envelope + Swept-CBF MPPI to VelocityAdapter.

Opt-in only (conformal_cbf_mode != 'off'). Never bypasses motion_guard: output still goes through
VelocityAdapter's stamped request topic -> nav_runtime -> motion_guard -> /cmd_vel.
"""
from collections import deque
import json
import math
import time

import numpy as np
from geometry_msgs.msg import Twist
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .cbf_mppi_core import ConformalCBFMppiController, MPPIConfig, OccupancySDF
from .conformal_envelope import AdaptiveConformalEnvelope, ConformalTube
from .geometry import ackermann_limit
from .maneuver import FLOOR, Maneuver
from .online_sysid import DynamicsEstimate, predict_batch
from .swept_cbf import ShieldLimits, project_safe_cmd, transform_scan_points

VALID_MODES = ('shield_only', 'no_sysid', 'full_cbf_mppi')
DRIVER_HOLD_WINDOW_S = 0.55
SCAN_MAX_RANGE_M = 2.5
SCAN_MAX_AGE_S = 0.5


def _extract_active_leg(pose, path):
    """Truncate odom-frame transformed plan from nearest waypoint to the first cusp."""
    if not pose or not path:
        return np.empty((0, 2), dtype=float), 1
    px, py, pyaw = pose
    i0 = min(range(len(path)), key=lambda i: (path[i][0] - px) ** 2 + (path[i][1] - py) ** 2)
    pts = [path[i0]]
    headings = []
    for p in path[i0 + 1:]:
        dx, dy = p[0] - pts[-1][0], p[1] - pts[-1][1]
        if dx * dx + dy * dy < 4e-6:  # < 2 mm duplicate
            continue
        hd = math.atan2(dy, dx)
        if headings and math.cos(hd - headings[-1]) < 0.0:
            break
        headings.append(hd)
        pts.append(p)
    if not headings:
        if len(path) >= 2:
            last_p = path[-1]
            for prev_p in reversed(path[:-1]):
                dx, dy = last_p[0] - prev_p[0], last_p[1] - prev_p[1]
                if dx * dx + dy * dy >= 4e-6:
                    hd = math.atan2(dy, dx)
                    gear = 1 if math.cos(hd - pyaw) >= 0.0 else -1
                    return np.asarray([prev_p, last_p], dtype=float), gear
        return np.asarray(pts, dtype=float), 1
    gear = 1 if math.cos(headings[0] - pyaw) >= 0.0 else -1
    return np.asarray(pts, dtype=float), gear


class ConformalCBFBridge:
    """Adapter-side wrapper running Online SysID, ACI tube, and Swept-CBF MPPI at 20 Hz."""

    def __init__(
        self,
        node,
        mode: str,
        limits: ShieldLimits,
        *,
        reset_on_epoch: bool = True,
        yaw_margin: float = 0.90,
        num_samples: int = 200,
        horizon: int = 20,
    ):
        if mode not in VALID_MODES:
            raise ValueError(f'Invalid conformal_cbf_mode={mode!r}; expected one of {VALID_MODES}')
        self.node = node
        self.mode = mode
        self.limits = limits
        self.reset_on_epoch = bool(reset_on_epoch)
        self.yaw_margin = float(yaw_margin)

        nominal = DynamicsEstimate(
            alpha_left=1.0,
            alpha_right=1.0,
            bias_k=0.0,
            gamma_k=0.70,
            gamma_v=0.30,
            a_brake=0.35,
            delay_steps=1,
        )
        use_sysid = mode in ('shield_only', 'full_cbf_mppi')
        use_conformal = mode in ('shield_only', 'full_cbf_mppi')
        use_cbf_cost = mode in ('no_sysid', 'full_cbf_mppi')

        cfg = MPPIConfig(
            dt=0.05,
            horizon=int(horizon),
            num_samples=int(num_samples),
            temperature=0.30,
            k_std=0.45,
            smooth_alpha=0.60,
            w_heading=6.5,
            w_dk=1.8,
            w_dv=3.0,
            use_sysid=use_sysid,
            use_conformal=use_conformal,
            use_cbf_cost=use_cbf_cost,
            use_projection=True,
            baseline_heuristics=False,
            enable_internal_escape=False,
            stop_tol_m=0.05,
            max_pad_m=0.08,
            yaw_margin=self.yaw_margin,
        )
        self.ctrl = ConformalCBFMppiController(cfg, limits, nominal_dyn=nominal)
        self.ctrl._external_feedback = True
        self.maneuver = Maneuver(limits.min_turn_radius_m) if limits.min_turn_radius_m > 0.0 else None

        # Feedback caches
        self._base_frame = str(node.get_parameter('base_frame').value)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, node)
        self._scan_tf_cache = {}
        self._wheel_vw = (0.0, 0.0)
        self._wheel_at = -math.inf
        self._last_cmd_vel = (0.0, 0.0)
        self._emitted_buf = deque(maxlen=64)
        self._scan_pts = None
        self._scan_at = -math.inf
        self._scan_frame_warned = set()

        # Cached OccupancySDF (recomputed only when /local_costmap/costmap updates)
        self._sdf = None
        self._grid_arr = None
        self._sdf_key = None

        # Epoch and speed-limit bookkeeping
        self._last_epoch = None
        self._limit_sent = -math.inf
        self._shield_exec_history = deque(maxlen=32)

        # Telemetry
        self.debug_pub = node.create_publisher(String, '/navigation/conformal_debug', 1)
        node.create_subscription(Odometry, '/odom', self._on_wheel_odom, 1)
        node.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)
        node.create_subscription(LaserScan, '/scan', self._on_scan, 1)
        node.get_logger().info(
            f'ConformalCBFBridge enabled: mode={mode} max_v={limits.max_linear_mps:.2f} '
            f'max_rev={limits.max_reverse_mps:.2f} guard_w={limits.max_angular_rps:.2f} '
            f'yaw_margin={self.yaw_margin:.2f} K={num_samples} H={horizon}'
        )

    def _on_wheel_odom(self, msg: Odometry) -> None:
        v = float(msg.twist.twist.linear.x)
        w = float(msg.twist.twist.angular.z)
        if math.isfinite(v) and math.isfinite(w):
            self._wheel_vw = (v, w)
            self._wheel_at = time.monotonic()

    def _on_cmd_vel(self, msg: Twist) -> None:
        v = float(msg.linear.x)
        w = float(msg.angular.z)
        if math.isfinite(v) and math.isfinite(w):
            now = time.monotonic()
            self._last_cmd_vel = (v, w)
            self._emitted_buf.append((now, v, w))

    def _lookup_scan_tf(self, frame_id: str):
        cached = self._scan_tf_cache.get(frame_id)
        if cached is not None:
            return cached
        if frame_id in (self._base_frame, 'base_link', 'base_footprint') and self._base_frame in ('base_link', 'base_footprint'):
            tf_xyy = (0.0, 0.0, 0.0)
            self._scan_tf_cache[frame_id] = tf_xyy
            return tf_xyy
        try:
            tf = self._tf_buffer.lookup_transform(self._base_frame, frame_id, Time())
        except TransformException as exc:
            if frame_id not in self._scan_frame_warned:
                self._scan_frame_warned.add(frame_id)
                self.node.get_logger().warning(
                    f'Waiting for TF {self._base_frame}<-{frame_id} for ConformalCBFBridge scan alignment: {exc}'
                )
            return None
        tr = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        tf_xyy = (float(tr.x), float(tr.y), float(yaw))
        self._scan_tf_cache[frame_id] = tf_xyy
        self.node.get_logger().info(
            f'ConformalCBFBridge resolved scan TF {self._base_frame}<-{frame_id}: '
            f'x={tf_xyy[0]:.3f}m y={tf_xyy[1]:.3f}m yaw={math.degrees(tf_xyy[2]):.2f}deg'
        )
        return tf_xyy

    def _on_scan(self, msg: LaserScan) -> None:
        tf_xyy = self._lookup_scan_tf(msg.header.frame_id)
        if tf_xyy is None:
            return
        self._scan_pts = transform_scan_points(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
            tx=tf_xyy[0],
            ty=tf_xyy[1],
            tyaw=tf_xyy[2],
            max_range=SCAN_MAX_RANGE_M,
        )
        self._scan_at = time.monotonic()

    def _recent_emitted(self, now: float) -> list[tuple[float, float]]:
        cutoff = now - DRIVER_HOLD_WINDOW_S
        while self._emitted_buf and self._emitted_buf[0][0] < cutoff:
            self._emitted_buf.popleft()
        dedup = {}
        for _, v, w in self._emitted_buf:
            if abs(v) > 1e-4:
                dedup[(round(v, 3), round(w, 3))] = (v, w)
        return list(dedup.values())

    def _get_sdf(self, grid):
        if grid is None:
            return None, None
        info = grid.info
        if info.width <= 0 or info.height <= 0 or len(grid.data) != info.width * info.height:
            return None, None
        key = (grid.header.stamp.sec, grid.header.stamp.nanosec, info.width, info.height, id(grid))
        if key != self._sdf_key or self._sdf is None:
            arr = np.asarray(grid.data, dtype=np.int16).reshape(info.height, info.width)
            res = float(info.resolution)
            ox = float(info.origin.position.x)
            oy = float(info.origin.position.y)
            if self._sdf is not None and self._sdf.height == info.height and self._sdf.width == info.width:
                self._sdf.resolution = res
                self._sdf.origin_x = ox
                self._sdf.origin_y = oy
                self._sdf.update_grid(arr)
            else:
                self._sdf = OccupancySDF(arr, res, ox, oy)
            self._grid_arr = arr
            self._sdf_key = key
        return self._sdf, self._grid_arr

    def _reset_state(self) -> None:
        self.ctrl.reset()
        self.ctrl._external_feedback = True
        if self.maneuver:
            self.maneuver.reset()
        self._emitted_buf.clear()
        self._last_cmd_vel = (0.0, 0.0)
        self._shield_exec_history.clear()

    def _fresh_view(self):
        """Lightweight freshness check matching mppi.Preview.limits without running obstacles()/path_room()."""
        preview = self.node.preview
        now_ns = self.node.get_clock().now().nanoseconds

        def fresh(msg, age_s):
            if msg is None or msg.header.frame_id != 'odom':
                return False
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            return stamp_ns > 0 and 0 <= now_ns - stamp_ns <= age_s * 1e9

        if (
            not fresh(preview.path, 0.5)
            or not fresh(preview.odom, 0.5)
            or preview.odom.child_frame_id != 'base_footprint'
        ):
            return None, [], None, None
        p = preview.odom.pose.pose
        q = p.orientation
        path = [(a.pose.position.x, a.pose.position.y) for a in preview.path.poses]
        pose = (p.position.x, p.position.y, 2.0 * math.atan2(q.z, q.w))
        if (
            not 0.99 <= math.hypot(q.z, q.w) <= 1.01
            or not all(map(math.isfinite, pose))
            or any(not math.isfinite(x) or not math.isfinite(y) for x, y in path)
        ):
            return None, [], None, None
        end = preview.path.poses[-1].pose.orientation if path else None
        end_yaw = 2.0 * math.atan2(end.z, end.w) if end is not None else None
        grid = preview.grid if fresh(preview.grid, 0.75) else None
        return pose, path, end_yaw, grid

    def _publish_speed_limit(self, now: float) -> None:
        if now - self._limit_sent >= 0.25:
            limit = SpeedLimit(percentage=False, speed_limit=float(self.limits.max_linear_mps))
            limit.header.stamp = self.node.get_clock().now().to_msg()
            self.node.limit_pub.publish(limit)
            self._limit_sent = now

    def _clamp_output(self, v: float, w: float) -> tuple[float, float]:
        v = max(-self.limits.max_reverse_mps, min(self.limits.max_linear_mps, float(v)))
        return ackermann_limit(v, float(w), self.limits.min_turn_radius_m, self.limits.max_angular_rps)

    def _shield_step(self, pose, path, end, v_raw, w_raw, scan_pts, measured_vw, emitted_vw, now):
        v_meas, w_meas = measured_vw
        k_meas = max(-3.3, min(3.3, w_meas / v_meas)) if abs(v_meas) > 0.08 else 0.0
        state0 = np.array([pose[0], pose[1], pose[2], v_meas, k_meas], dtype=float)

        # Online SysID & ACI updates driven by real post-guard /cmd_vel
        v_exec, w_exec = self._last_cmd_vel
        k_exec = (w_exec / v_exec) if abs(v_exec) > 0.04 else 0.0
        self.ctrl.sysid.push_command(v_exec, k_exec)
        dyn_est = self.ctrl.sysid.update(v_meas, w_meas)

        L = self.ctrl.conformal.horizon_steps
        if len(self._shield_exec_history) >= L:
            s_old, _, _ = self._shield_exec_history[0]
            cmds_seq = np.array([[vc, kc] for _, vc, kc in list(self._shield_exec_history)[:L]], dtype=float)
            if np.max(np.abs(cmds_seq[:, 0])) > 0.06:
                s_pred = s_old.reshape(1, 5).copy()
                for t_i in range(L):
                    s_pred = predict_batch(s_pred, cmds_seq[t_i:t_i + 1], dyn_est, dt=self.ctrl.cfg.dt)
                dx = pose[0] - float(s_pred[0, 0])
                dy = pose[1] - float(s_pred[0, 1])
                pyaw = float(s_pred[0, 2])
                c_p, s_p = math.cos(pyaw), math.sin(pyaw)
                self.ctrl.conformal.update_scores(
                    abs(c_p * dx + s_p * dy), abs(-s_p * dx + c_p * dy),
                    speed_mps=float(np.mean(np.abs(cmds_seq[:, 0]))),
                )
            self._shield_exec_history.popleft()
        tube = self.ctrl.conformal.tube

        # Choose raw candidate from Maneuver (reverse/sharp turn/pivot) or Nav2 C++ MPPI
        dist_rem = (self.node.status or {}).get('distance_remaining')
        end_eff = end if (type(dist_rem) in (int, float) and dist_rem > 0.5) else None
        track = self.maneuver and self.maneuver.step(pose, path, v_raw, now, end_eff)
        if track:
            gear, bend = track
            v_cand = gear * max(FLOOR, self.limits.max_reverse_mps * 0.6 if gear < 0 else self.limits.max_linear_mps * 0.65)
            w_cand = v_cand * bend
        else:
            v_cand, w_cand = float(v_raw), float(w_raw)

        self._shield_exec_history.append((state0, float(v_exec), float(k_exec)))
        v_safe, w_safe, modified, h_safe = project_safe_cmd(
            v_cand, w_cand, scan_pts, measured_vw, emitted_vw,
            dyn_est, tube, self.limits, yaw_margin=self.yaw_margin,
        )
        info = {
            'alpha_left': dyn_est.alpha_left,
            'alpha_right': dyn_est.alpha_right,
            'bias_k': dyn_est.bias_k,
            'a_brake': dyn_est.a_brake,
            'a_brake_lcb': dyn_est.a_brake_lcb,
            'pad_long_m': tube.pad_long_m,
            'pad_lat_m': tube.pad_lat_m,
            'alpha_t': tube.alpha_t,
            'conformal_cov': tube.empirical_coverage,
            'modified': bool(modified),
            'h_safe': float(h_safe) if math.isfinite(h_safe) else 10.0,
        }
        return v_safe, w_safe, info

    def _publish_debug(self, info: dict, solve_ms: float, leg_gear: int, v_cmd: float, w_cmd: float) -> None:
        payload = {
            'mode': self.mode,
            'solve_ms': round(solve_ms, 2),
            'alpha_left': round(float(info.get('alpha_left', 1.0)), 4),
            'alpha_right': round(float(info.get('alpha_right', 1.0)), 4),
            'bias_k': round(float(info.get('bias_k', 0.0)), 4),
            'a_brake': round(float(info.get('a_brake', 0.35)), 4),
            'a_brake_lcb': round(float(info.get('a_brake_lcb', info.get('a_brake', 0.35))), 4),
            'pad_long_m': round(float(info.get('pad_long_m', 0.0)), 4),
            'pad_lat_m': round(float(info.get('pad_lat_m', 0.0)), 4),
            'alpha_t': round(float(info.get('alpha_t', 0.05)), 4),
            'conformal_cov': round(float(info.get('conformal_cov', 1.0)), 4),
            'modified': bool(info.get('modified', False)),
            'h_safe': round(float(info.get('h_safe', 10.0)), 4),
            'leg_gear': int(leg_gear),
            'v_cmd': round(float(v_cmd), 4),
            'w_cmd': round(float(w_cmd), 4),
        }
        self.debug_pub.publish(String(data=json.dumps(payload)))

    def compute(self, v_raw: float, w_raw: float, now: float) -> tuple[float, float]:
        t0 = time.perf_counter()
        status = self.node.status or {}
        epoch = status.get('armed_epoch')
        if self.reset_on_epoch and type(epoch) is int and epoch >= 0 and epoch != self._last_epoch:
            self._last_epoch = epoch
            self._reset_state()

        pose, path, end, fresh_grid = self._fresh_view()
        self._publish_speed_limit(now)

        if self.node.allowed_since is None or self.node.gap_failed or pose is None or not path:
            if self.maneuver:
                self.maneuver.reset()
            return 0.0, 0.0

        dist_rem = status.get('distance_remaining')
        if (
            abs(v_raw) < 1e-4
            and abs(w_raw) < 1e-4
            and type(dist_rem) in (int, float)
            and dist_rem < 0.12
        ):
            return 0.0, 0.0

        measured_vw = self._wheel_vw if (now - self._wheel_at <= 0.5) else (0.0, 0.0)
        emitted_vw = self._recent_emitted(now)
        sdf, grid_arr = self._get_sdf(fresh_grid)

        if self._scan_pts is not None and (now - self._scan_at <= SCAN_MAX_AGE_S):
            scan_pts = self._scan_pts
        elif sdf is not None and grid_arr is not None:
            scan_pts = sdf.obstacle_points_in_body(pose, grid_arr, reach_m=1.65)
        else:
            scan_pts = np.empty((0, 2), dtype=float)

        # Single-point cusp heading pivot or final goal creep handling
        if len(path) == 1:
            end_eff = end if (type(dist_rem) in (int, float) and dist_rem > 0.5) else None
            piv = self.maneuver.pivot(pose, path[0], end_eff, now) if (self.maneuver and end_eff is not None) else None
            v_p = w_p = 0.0
            gear = 1
            if piv is not None:
                gear, bend = piv
                v_p = gear * min(0.12, self.limits.max_reverse_mps if gear < 0 else self.limits.max_linear_mps)
                w_p = v_p * bend
            elif end_eff is None and math.dist(pose[:2], path[0]) > 0.06:
                dx, dy = path[0][0] - pose[0], path[0][1] - pose[1]
                ahead = dx * math.cos(pose[2]) + dy * math.sin(pose[2])
                left = dy * math.cos(pose[2]) - dx * math.sin(pose[2])
                gear = 1 if ahead >= 0.0 else -1
                v_p = gear * min(0.08, self.limits.max_reverse_mps if gear < 0 else self.limits.max_linear_mps)
                max_k = 1.0 / self.limits.min_turn_radius_m if self.limits.min_turn_radius_m > 0.0 else 0.0
                if abs(ahead) > 0.02:
                    bend = max(-max_k, min(max_k, 2.0 * left / (ahead * ahead + left * left)))
                else:
                    bend = 0.0
                w_p = v_p * bend
            if v_p != 0.0:
                dyn_est = self.ctrl._active_dynamics()
                tube = self.ctrl._active_tube()
                v_cmd, w_cmd, mod, h_s = project_safe_cmd(
                    v_p, w_p, scan_pts, measured_vw, emitted_vw,
                    dyn_est, tube, self.limits, yaw_margin=self.yaw_margin,
                )
                self.ctrl.record_executed(*self._last_cmd_vel)
                v_cmd, w_cmd = self._clamp_output(v_cmd, w_cmd)
                self._publish_debug(
                    {
                        'alpha_left': dyn_est.alpha_left, 'alpha_right': dyn_est.alpha_right,
                        'bias_k': dyn_est.bias_k, 'a_brake': dyn_est.a_brake,
                        'a_brake_lcb': dyn_est.a_brake_lcb,
                        'pad_long_m': tube.pad_long_m, 'pad_lat_m': tube.pad_lat_m,
                        'alpha_t': tube.alpha_t, 'conformal_cov': tube.empirical_coverage,
                        'modified': bool(mod), 'h_safe': float(h_s) if math.isfinite(h_s) else 10.0,
                    },
                    (time.perf_counter() - t0) * 1000.0, gear, v_cmd, w_cmd,
                )
                return v_cmd, w_cmd
            return 0.0, 0.0

        leg_pts, leg_gear = _extract_active_leg(pose, path)
        if self.mode == 'shield_only':
            v_cmd, w_cmd, info = self._shield_step(
                pose, path, end, v_raw, w_raw, scan_pts, measured_vw, emitted_vw, now
            )
        else:
            if sdf is None or grid_arr is None:
                return 0.0, 0.0
            v_cmd, w_cmd, info = self.ctrl.step(
                pose, measured_vw, emitted_vw, sdf, grid_arr, leg_pts, leg_gear, now,
                scan_points_body=scan_pts,
            )
            self.ctrl.record_executed(*self._last_cmd_vel)
            dyn_est = self.ctrl._active_dynamics()
            info['a_brake_lcb'] = dyn_est.a_brake_lcb

        v_cmd, w_cmd = self._clamp_output(v_cmd, w_cmd)
        solve_ms = (time.perf_counter() - t0) * 1000.0
        self._publish_debug(info, solve_ms, leg_gear, v_cmd, w_cmd)
        return v_cmd, w_cmd
