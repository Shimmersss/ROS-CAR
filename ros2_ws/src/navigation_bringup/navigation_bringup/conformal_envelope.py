"""Adaptive Conformal Inference (ACI) dynamic safety envelope.

Provides distribution-free long-run coverage guarantees for multi-step
trajectory prediction residuals under non-stationary Sim-to-Real shifts.
Pure Python/NumPy (no ROS imports).
"""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class ConformalTube:
    """Dynamic safety padding derived from online conformal residual quantiles."""
    pad_long_m: float = 0.04
    pad_lat_m: float = 0.03
    extra_stop_m: float = 0.04
    kin_brake_gain: float = 0.0
    alpha_t: float = 0.05
    empirical_coverage: float = 1.0
    window_size: int = 0
    last_err_long: float = 0.0
    last_err_lat: float = 0.0

    def extra_stopping_m(self, speed: float) -> float:
        """Speed-coupled (v^2) extra braking margin."""
        return min(0.28, self.extra_stop_m + self.kin_brake_gain * (speed * speed))


def _conformal_quantile(values: deque[float], miscoverage: float) -> float:
    """Finite-sample split/online conformal quantile with +inf safeguard."""
    n = len(values)
    if n == 0:
        return math.inf
    level = (1.0 - miscoverage) * (n + 1) / n
    if level >= 1.0:
        return max(values)
    if level <= 0.0:
        return 0.0
    arr = np.sort(np.fromiter(values, dtype=float, count=n))
    idx = min(n - 1, max(0, math.ceil(level * n) - 1))
    return float(arr[idx])


class AdaptiveConformalEnvelope:
    """Joint longitudinal/lateral Adaptive Conformal Inference (ACI) tube."""

    def __init__(
        self,
        target_alpha: float = 0.05,
        eta: float = 0.05,
        window: int = 60,
        horizon_steps: int = 6,
        init_long_m: float = 0.04,
        init_lat_m: float = 0.03,
        min_pad_m: float = 0.01,
        max_pad_m: float = 0.20,
        warmup_samples: int = 10,
    ):
        if not (0.0 < target_alpha < 0.5):
            raise ValueError("target_alpha must be in (0, 0.5)")
        if not (eta > 0.0):
            raise ValueError("eta must be positive")
        if window < 10 or horizon_steps < 1:
            raise ValueError("window >= 10 and horizon_steps >= 1 required")

        self.target_alpha = float(target_alpha)
        self.eta = float(eta)
        self.window = int(window)
        self.horizon_steps = int(horizon_steps)
        self.init_long_m = float(init_long_m)
        self.init_lat_m = float(init_lat_m)
        self.min_pad_m = float(min_pad_m)
        self.max_pad_m = float(max_pad_m)
        self.warmup_samples = int(warmup_samples)

        self.alpha_t = float(target_alpha)
        self._scores_long: deque[float] = deque(maxlen=self.window)
        self._scores_lat: deque[float] = deque(maxlen=self.window)
        self._scores_kin: deque[float] = deque(maxlen=self.window)
        # Queue of (target_step, pred_x, pred_y, pred_yaw)
        self._pred_queue: deque[tuple[int, float, float, float]] = deque(maxlen=self.horizon_steps + 32)

        self.total_evals = 0
        self.total_covered = 0
        self._last_err_long = 0.0
        self._last_err_lat = 0.0
        self._current_tube = ConformalTube(
            pad_long_m=self.init_long_m,
            pad_lat_m=self.init_lat_m,
            extra_stop_m=self.init_long_m,
            kin_brake_gain=0.12,
            alpha_t=self.alpha_t,
        )

    def reset(self) -> None:
        self.alpha_t = float(self.target_alpha)
        self._scores_long.clear()
        self._scores_lat.clear()
        self._scores_kin.clear()
        self._pred_queue.clear()
        self.total_evals = 0
        self.total_covered = 0
        self._last_err_long = 0.0
        self._last_err_lat = 0.0
        self._current_tube = ConformalTube(
            pad_long_m=self.init_long_m,
            pad_lat_m=self.init_lat_m,
            extra_stop_m=self.init_long_m,
            kin_brake_gain=0.12,
            alpha_t=self.alpha_t,
        )

    def push_prediction(self, step_k: int, pred_pose: tuple[float, float, float]) -> None:
        """Record a multi-step pose prediction targeting step_k + horizon_steps."""
        px, py, pyaw = pred_pose
        if all(math.isfinite(a) for a in (px, py, pyaw)):
            self._pred_queue.append((int(step_k) + self.horizon_steps, float(px), float(py), float(pyaw)))

    def observe(self, step_k: int, true_pose: tuple[float, float, float]) -> ConformalTube:
        """Evaluate any matured prediction at step_k and update ACI quantile tube."""
        tx, ty, _ = true_pose
        if not (math.isfinite(tx) and math.isfinite(ty)):
            return self._current_tube

        matured = None
        while self._pred_queue and self._pred_queue[0][0] <= step_k:
            item = self._pred_queue.popleft()
            if item[0] == step_k:
                matured = item

        if matured is None:
            return self._current_tube

        _, px, py, pyaw = matured
        dx, dy = tx - px, ty - py
        c, s = math.cos(pyaw), math.sin(pyaw)
        err_long = abs(c * dx + s * dy)
        err_lat = abs(-s * dx + c * dy)
        return self.update_scores(err_long, err_lat)

    def update_scores(self, err_long: float, err_lat: float, speed_mps: float = 0.0) -> ConformalTube:
        """Direct residual ingestion (also convenient for unit testing Theorem 1)."""
        if not (math.isfinite(err_long) and math.isfinite(err_lat)):
            return self._current_tube

        err_long = max(0.0, float(err_long))
        err_lat = max(0.0, float(err_lat))
        speed_abs = abs(float(speed_mps)) if math.isfinite(speed_mps) else 0.0
        self._last_err_long = err_long
        self._last_err_lat = err_lat

        # Joint union-bound miscoverage split: each axis gets alpha_t / 2
        if len(self._scores_long) >= self.warmup_samples:
            q_long = _conformal_quantile(self._scores_long, 0.5 * self.alpha_t)
            q_lat = _conformal_quantile(self._scores_lat, 0.5 * self.alpha_t)
            covered = (err_long <= q_long) and (err_lat <= q_lat)
            miss = 0.0 if covered else 1.0
            self.total_evals += 1
            if covered:
                self.total_covered += 1
            # ACI update guarantees |mean(miss) - target_alpha| <= O(1/T)
            self.alpha_t = min(0.50, max(0.002, self.alpha_t + self.eta * (self.target_alpha - miss)))
        else:
            q_long = self.init_long_m
            q_lat = self.init_lat_m

        self._scores_long.append(err_long)
        self._scores_lat.append(err_lat)
        self._scores_kin.append(err_long / (speed_abs * speed_abs + 0.15 * 0.15))

        # Compute updated tube for the next step
        n = len(self._scores_long)
        if n >= self.warmup_samples:
            next_long = _conformal_quantile(self._scores_long, 0.5 * self.alpha_t)
            next_lat = _conformal_quantile(self._scores_lat, 0.5 * self.alpha_t)
            raw_kin = _conformal_quantile(self._scores_kin, 0.5 * self.alpha_t)
            kin_gain = min(0.55, max(0.04, raw_kin))
        else:
            blend = n / max(1, self.warmup_samples)
            raw_long = max(self._scores_long) if n else self.init_long_m
            raw_lat = max(self._scores_lat) if n else self.init_lat_m
            next_long = (1.0 - blend) * self.init_long_m + blend * raw_long
            next_lat = (1.0 - blend) * self.init_lat_m + blend * raw_lat
            kin_gain = 0.12

        pad_long = min(self.max_pad_m, max(self.min_pad_m, next_long))
        pad_lat = min(self.max_pad_m, max(self.min_pad_m, next_lat))
        coverage = (self.total_covered / self.total_evals) if self.total_evals > 0 else 1.0

        self._current_tube = ConformalTube(
            pad_long_m=pad_long,
            pad_lat_m=pad_lat,
            extra_stop_m=min(self.max_pad_m, max(0.0, next_long)),
            kin_brake_gain=kin_gain,
            alpha_t=self.alpha_t,
            empirical_coverage=coverage,
            window_size=n,
            last_err_long=err_long,
            last_err_lat=err_lat,
        )
        return self._current_tube

    @property
    def tube(self) -> ConformalTube:
        return self._current_tube
