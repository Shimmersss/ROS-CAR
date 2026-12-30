"""Delay-compensated online asymmetric Ackermann residual identification.

Pure Python/NumPy (no ROS imports). Designed for 20 Hz closed-loop execution
on Jetson Orin Nano and offline rosbag replay.
"""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np


# Physical curvature ceiling consistent with motion_guard/safety.py (R_min >= 0.30 m).
MAX_IDENT_CURVATURE = 1.0 / 0.28


@dataclass(frozen=True)
class DynamicsEstimate:
    """Current identified Ackermann execution parameters at 20 Hz."""
    alpha_left: float = 1.0      # Gain for positive curvature commands (left turn)
    alpha_right: float = 1.0     # Gain for negative curvature commands (right turn)
    bias_k: float = 0.0          # Zero-steering curvature bias (rad/m)
    gamma_k: float = 0.65        # First-order steering step gain per dt
    gamma_v: float = 0.30        # First-order velocity step gain per dt
    a_brake: float = 0.35        # Effective coasting/braking deceleration (m/s^2)
    a_brake_std: float = 0.06    # Uncertainty std of braking deceleration estimate (m/s^2)
    alpha_left_std: float = 0.16  # Uncertainty std of left-turn gain (from RLS covariance)
    alpha_right_std: float = 0.16 # Uncertainty std of right-turn gain (from RLS covariance)
    delay_steps: int = 2         # Equivalent command delay steps (at dt=0.05 s)

    @property
    def a_brake_lcb(self) -> float:
        """Lower confidence bound on braking deceleration for safety-critical checks."""
        return max(0.16, self.a_brake - 1.15 * self.a_brake_std)

    def effective_curvature_ucb(self, k_cmd: float) -> float:
        """Worst-case tighter curvature magnitude using RLS covariance upper bound."""
        if k_cmd >= 0.0:
            gain = min(1.55, self.alpha_left + 1.35 * self.alpha_left_std)
        else:
            gain = min(1.55, self.alpha_right + 1.35 * self.alpha_right_std)
        k_eff = gain * k_cmd + self.bias_k
        return max(-MAX_IDENT_CURVATURE, min(MAX_IDENT_CURVATURE, k_eff))

    def effective_curvature(self, k_cmd: float) -> float:
        gain = self.alpha_left if k_cmd >= 0.0 else self.alpha_right
        k_eff = gain * k_cmd + self.bias_k
        return max(-MAX_IDENT_CURVATURE, min(MAX_IDENT_CURVATURE, k_eff))

    def invert_curvature(self, k_desired: float) -> float:
        """Compute command curvature that yields k_desired under current asymmetry."""
        k_shifted = k_desired - self.bias_k
        if k_shifted >= 0.0:
            return k_shifted / max(self.alpha_left, 0.25)
        return k_shifted / max(self.alpha_right, 0.25)


def predict_batch(
    states: np.ndarray,
    cmds: np.ndarray,
    est: DynamicsEstimate,
    dt: float = 0.05,
    max_curvature: float = MAX_IDENT_CURVATURE,
) -> np.ndarray:
    """Vectorized one-step Ackermann rollout for states (K, 5) and cmds (K, 2).

    state = [x, y, yaw, v, kappa]
    cmd   = [v_cmd, k_cmd]
    """
    x = states[:, 0]
    y = states[:, 1]
    yaw = states[:, 2]
    v = states[:, 3]
    kappa = states[:, 4]

    v_cmd = cmds[:, 0]
    k_cmd = cmds[:, 1]

    # Asymmetric steering target with zero bias
    gain = np.where(k_cmd >= 0.0, est.alpha_left, est.alpha_right)
    k_target = np.clip(gain * k_cmd + est.bias_k, -max_curvature, max_curvature)
    kappa_next = kappa + est.gamma_k * (k_target - kappa)
    kappa_next = np.clip(kappa_next, -max_curvature, max_curvature)

    # Bandwidth-mismatched longitudinal update with coasting/braking deceleration limit
    dv_first_order = est.gamma_v * (v_cmd - v)
    braking = (v * v_cmd <= 0.0) | (np.abs(v_cmd) < np.abs(v))
    max_brake_dv = est.a_brake * dt
    dv_braked = np.clip(v_cmd - v, -max_brake_dv, max_brake_dv)
    # Use the slower (more conservative) deceleration when braking/coasting to rest
    dv = np.where(
        braking,
        np.sign(v_cmd - v) * np.minimum(np.abs(dv_first_order), np.abs(dv_braked)),
        dv_first_order,
    )
    v_next = v + dv

    # Exact rear-axle circular arc kinematics over dt using average speed & curvature
    v_mid = 0.5 * (v + v_next)
    k_mid = 0.5 * (kappa + kappa_next)
    ds = v_mid * dt
    dtheta = ds * k_mid
    half_theta = 0.5 * dtheta
    safe_half = np.where(np.abs(half_theta) < 1e-6, 1.0, half_theta)
    sinc_half = np.where(
        np.abs(half_theta) < 1e-6,
        1.0 - (half_theta * half_theta) / 6.0,
        np.sin(safe_half) / safe_half,
    )
    chord = ds * sinc_half

    x_next = x + chord * np.cos(yaw + half_theta)
    y_next = y + chord * np.sin(yaw + half_theta)
    yaw_next = yaw + dtheta

    return np.column_stack((x_next, y_next, yaw_next, v_next, kappa_next))


class OnlineAsymmetricSysID:
    """Delay-aligned regularized forgetting RLS estimator for mini_akm dynamics."""

    def __init__(
        self,
        dt: float = 0.05,
        prior: DynamicsEstimate | None = None,
        lambda_lat: float = 0.94,
        lambda_lon: float = 0.98,
        brake_alpha: float = 0.12,
        min_speed_lat: float = 0.08,
        min_speed_lon: float = 0.05,
    ):
        self.dt = float(dt)
        self.prior = prior if prior is not None else DynamicsEstimate()
        self.lambda_lat = float(lambda_lat)
        self.lambda_lon = float(lambda_lon)
        self.brake_alpha = float(brake_alpha)
        self.min_speed_lat = float(min_speed_lat)
        self.min_speed_lon = float(min_speed_lon)

        # Decoupled scalar RLS lateral estimators (prevents left/right cross-talk)
        self.alpha_left = float(self.prior.alpha_left)
        self.alpha_right = float(self.prior.alpha_right)
        self.bias_k = float(self.prior.bias_k)
        self.gamma_k = float(self.prior.gamma_k)
        self.P_al = 0.25
        self.P_ar = 0.25
        self.P_gk = 0.08

        # Longitudinal active tracking scalar RLS: v_{k+1} - v_k = gamma_v * (v_cmd - v_k)
        self.gamma_v = float(self.prior.gamma_v)
        self.P_lon = 0.10
        self.a_brake = float(self.prior.a_brake)
        self.a_brake_std = float(self.prior.a_brake_std)

        # Delay-alignment command buffer storing (v_cmd, k_cmd)
        self.delay_steps = max(0, int(self.prior.delay_steps))
        self._cmd_buf: deque[tuple[float, float]] = deque(maxlen=max(1, self.delay_steps + 2))
        self._prev_obs: tuple[float, float] | None = None  # (v_meas, k_meas)

        self.lat_updates = 0
        self.lon_updates = 0
        self.brake_updates = 0

    def reset(self) -> None:
        self.alpha_left = float(self.prior.alpha_left)
        self.alpha_right = float(self.prior.alpha_right)
        self.bias_k = float(self.prior.bias_k)
        self.gamma_k = float(self.prior.gamma_k)
        self.P_al = 0.25
        self.P_ar = 0.25
        self.P_gk = 0.08
        self.gamma_v = float(self.prior.gamma_v)
        self.P_lon = 0.10
        self.a_brake = float(self.prior.a_brake)
        self.a_brake_std = float(self.prior.a_brake_std)
        self._cmd_buf.clear()
        self._prev_obs = None
        self.lat_updates = 0
        self.lon_updates = 0
        self.brake_updates = 0

    def push_command(self, v_cmd: float, k_cmd: float) -> None:
        """Record the latest commanded (v_cmd, k_cmd) issued at the current step."""
        self._cmd_buf.append((float(v_cmd), float(k_cmd)))

    def _delayed_command(self) -> tuple[float, float] | None:
        if len(self._cmd_buf) <= self.delay_steps:
            return None
        return self._cmd_buf[-1 - self.delay_steps]

    def update(self, v_meas: float, w_meas: float) -> DynamicsEstimate:
        """Ingest new wheel feedback (v_meas, w_meas) and update parameter estimates."""
        if not (math.isfinite(v_meas) and math.isfinite(w_meas)):
            return self.estimate()

        if abs(v_meas) > self.min_speed_lat:
            k_meas = max(-MAX_IDENT_CURVATURE, min(MAX_IDENT_CURVATURE, w_meas / v_meas))
        else:
            k_meas = self._prev_obs[1] if self._prev_obs is not None else 0.0

        delayed = self._delayed_command()
        if self._prev_obs is not None and delayed is not None:
            v_prev, k_prev = self._prev_obs
            v_cmd_d, k_cmd_d = delayed

            # --- Decoupled lateral asymmetric curvature RLS update ---
            if (
                abs(v_prev) > self.min_speed_lat
                and abs(v_meas) > self.min_speed_lat
                and abs(v_cmd_d) > self.min_speed_lon
            ):
                y_lat = k_meas - k_prev
                if abs(y_lat) < 4.0:  # reject obvious outlier spikes
                    # 1. Estimate steering step gain gamma_k on curvature transitions
                    k_pred_ss = (self.alpha_left if k_cmd_d >= 0.0 else self.alpha_right) * k_cmd_d + self.bias_k
                    phi_gk = k_pred_ss - k_prev
                    if abs(k_cmd_d - k_prev) > 0.25 and abs(phi_gk) > 0.15:
                        denom_g = self.lambda_lat + self.P_gk * phi_gk * phi_gk
                        k_gain_g = (self.P_gk * phi_gk) / denom_g
                        self.gamma_k = float(
                            np.clip(self.gamma_k + k_gain_g * (y_lat - phi_gk * self.gamma_k), 0.35, 0.92)
                        )
                        self.P_gk = (1.0 - k_gain_g * phi_gk) * self.P_gk / self.lambda_lat
                        self.P_gk = min(0.15, max(1e-4, 0.99 * self.P_gk + 0.01 * 0.08))

                    # 2. Implied steady-state curvature target under current gamma_k
                    k_target_obs = k_prev + y_lat / max(self.gamma_k, 0.35)
                    k_target_obs = max(-MAX_IDENT_CURVATURE, min(MAX_IDENT_CURVATURE, k_target_obs))

                    # 3. Completely decoupled left / right scalar RLS updates (no cross-talk!)
                    if k_cmd_d > 0.12:
                        y_a = k_target_obs - self.bias_k
                        innov = y_a - self.alpha_left * k_cmd_d
                        if abs(innov) > 0.25 * max(0.5, abs(k_cmd_d)):
                            self.P_al = min(0.35, self.P_al + 0.08)
                        denom_a = self.lambda_lat + self.P_al * k_cmd_d * k_cmd_d
                        gain_a = (self.P_al * k_cmd_d) / denom_a
                        self.alpha_left = float(
                            np.clip(self.alpha_left + gain_a * innov, 0.65, 1.60)
                        )
                        self.P_al = (1.0 - gain_a * k_cmd_d) * self.P_al / self.lambda_lat
                        self.P_al = min(0.35, max(0.02, self.P_al))
                        self.P_ar = min(0.30, self.P_ar + 2e-4)
                        self.lat_updates += 1
                    elif k_cmd_d < -0.12:
                        y_a = k_target_obs - self.bias_k
                        innov = y_a - self.alpha_right * k_cmd_d
                        if abs(innov) > 0.25 * max(0.5, abs(k_cmd_d)):
                            self.P_ar = min(0.35, self.P_ar + 0.08)
                        denom_a = self.lambda_lat + self.P_ar * k_cmd_d * k_cmd_d
                        gain_a = (self.P_ar * k_cmd_d) / denom_a
                        self.alpha_right = float(
                            np.clip(self.alpha_right + gain_a * innov, 0.65, 1.60)
                        )
                        self.P_ar = (1.0 - gain_a * k_cmd_d) * self.P_ar / self.lambda_lat
                        self.P_ar = min(0.35, max(0.02, self.P_ar))
                        self.P_al = min(0.30, self.P_al + 2e-4)
                        self.lat_updates += 1
                    elif abs(k_cmd_d) <= 0.10:
                        self.bias_k = float(
                            np.clip(0.96 * self.bias_k + 0.04 * (k_target_obs - k_cmd_d), -0.12, 0.12)
                        )
                        self.P_al = min(0.30, self.P_al + 2e-4)
                        self.P_ar = min(0.30, self.P_ar + 2e-4)

            # --- Longitudinal braking/coasting deceleration estimator ---
            speed_drop = abs(v_prev) - abs(v_meas)
            brake_observed = False
            if abs(v_prev) > 0.07 and abs(v_cmd_d) < abs(v_prev) - 0.05 and speed_drop > 0.0:
                a_obs = speed_drop / self.dt
                if 0.06 <= a_obs <= 1.20:
                    # Only treat as brake-limited when command delta exceeds typical deceleration
                    if abs(v_cmd_d) <= 0.02 or a_obs < 0.75 * abs(v_cmd_d - v_prev) / self.dt:
                        # Safety-asymmetric adaptation: react rapidly to sudden friction loss
                        alpha_b = max(self.brake_alpha, 0.28) if a_obs < (self.a_brake - 0.05) else self.brake_alpha
                        err_b = abs(a_obs - self.a_brake)
                        self.a_brake = float(
                            np.clip(
                                (1.0 - alpha_b) * self.a_brake + alpha_b * a_obs,
                                0.14,
                                0.85,
                            )
                        )
                        self.a_brake_std = float(
                            np.clip(0.82 * self.a_brake_std + 0.18 * max(0.02, err_b), 0.02, 0.10)
                        )
                        self.brake_updates += 1
                        brake_observed = True
            # --- Longitudinal active acceleration/tracking scalar RLS ---
            elif abs(v_cmd_d - v_prev) > 0.03:
                phi_v = v_cmd_d - v_prev
                y_v = v_meas - v_prev
                if abs(y_v) < 0.35:
                    denom_v = self.lambda_lon + self.P_lon * phi_v * phi_v
                    k_gain_v = (self.P_lon * phi_v) / denom_v
                    self.gamma_v = float(
                        np.clip(self.gamma_v + k_gain_v * (y_v - phi_v * self.gamma_v), 0.10, 0.90)
                    )
                    self.P_lon = (1.0 - k_gain_v * phi_v) * self.P_lon / self.lambda_lon
                    self.P_lon = min(0.50, max(1e-4, 0.99 * self.P_lon + 0.01 * 0.10))
                    self.lon_updates += 1

            # Observability-aware uncertainty growth during unexcited high-speed cruising
            if not brake_observed and abs(v_meas) > 0.20:
                self.a_brake_std = min(0.09, self.a_brake_std + 0.0012)

        self._prev_obs = (float(v_meas), float(k_meas))
        return self.estimate()

    def estimate(self) -> DynamicsEstimate:
        alpha_left_std = float(np.clip(0.40 * math.sqrt(max(0.0, self.P_al)), 0.04, 0.22))
        alpha_right_std = float(np.clip(0.40 * math.sqrt(max(0.0, self.P_ar)), 0.04, 0.22))
        return DynamicsEstimate(
            alpha_left=self.alpha_left,
            alpha_right=self.alpha_right,
            bias_k=self.bias_k,
            gamma_k=self.gamma_k,
            gamma_v=self.gamma_v,
            a_brake=self.a_brake,
            a_brake_std=self.a_brake_std,
            alpha_left_std=alpha_left_std,
            alpha_right_std=alpha_right_std,
            delay_steps=self.delay_steps,
        )
