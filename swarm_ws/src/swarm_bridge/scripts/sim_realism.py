#!/usr/bin/env python3
"""Tier-1 Sim-to-Real Realism Module (Pure Python + NumPy, zero rospy dependency).

Bridges the gap between ideal AirSim SimpleFlight and real-world forestry UAV flights:
  1. SoftCollisionEnvelope: treats raw LiDAR returns inside the real X8 rotor disc
     (r_xy <= 0.55 m, |z| <= 0.25 m) as real branch-strike collisions even when UE4
     pine foliage lacks physics collision meshes.
  2. RealisticLidarDegrader: injects MID-360S Gaussian range noise, sparse sunlight/dew
     outlier fly-points, occasional packet drops, and yaw-rate motion blur.
  3. WindAndActuatorModel: adds realistic command latency (120 ms), 1st-order actuator
     response lag (tau = 0.35 s), and smoothly varying under-canopy forest gusts.
  4. BatteryModel: tracks realistic flight endurance with thrust-dependent drain and
     enforces mandatory low-battery Return-To-Home (RTH).
"""
from collections import deque
import math
import numpy as np


class SoftCollisionEnvelope:
    """Detect real rotor-envelope branch intrusions directly from raw body-frame LiDAR."""

    def __init__(self, r_xy=0.55, z_lo=-0.14, z_hi=0.25, r_self_min=0.18, min_pts=2, cooldown_sec=1.5):
        self.r_xy = float(r_xy)
        self.z_lo = float(z_lo)
        self.z_hi = float(z_hi)
        self.r_self_min = float(r_self_min)
        self.min_pts = int(min_pts)
        self.cooldown_sec = float(cooldown_sec)
        self._last_fire = -1e9

    def check(self, lidar_body_flu, now_sec, airborne=True):
        """Return (triggered: bool, min_dist_m: float, n_intruding: int)."""
        if not airborne or lidar_body_flu is None or len(lidar_body_flu) == 0:
            return False, float("inf"), 0
        pts = np.asarray(lidar_body_flu, dtype=float)
        if pts.ndim != 2 or pts.shape[1] < 3:
            return False, float("inf"), 0
        d_xy = np.hypot(pts[:, 0], pts[:, 1])
        d_3d = np.sqrt(d_xy * d_xy + pts[:, 2] * pts[:, 2])
        mask = (
            (d_3d >= self.r_self_min)
            & (d_xy <= self.r_xy)
            & (pts[:, 2] >= self.z_lo)
            & (pts[:, 2] <= self.z_hi)
        )
        n_in = int(np.count_nonzero(mask))
        if n_in < self.min_pts:
            return False, float("inf"), n_in
        min_d = float(np.min(d_3d[mask]))
        if (float(now_sec) - self._last_fire) >= self.cooldown_sec:
            self._last_fire = float(now_sec)
            return True, min_d, n_in
        return False, min_d, n_in


class RealisticLidarDegrader:
    """Inject realistic MID-360S range noise, outlier fly-points, drops, and yaw-rate blur."""

    def __init__(
        self,
        range_sigma=0.025,
        outlier_frac=0.005,
        drop_prob=0.03,
        yaw_blur_sec=0.05,
        seed=42,
    ):
        self.range_sigma = float(range_sigma)
        self.outlier_frac = float(outlier_frac)
        self.drop_prob = float(drop_prob)
        self.yaw_blur_sec = float(yaw_blur_sec)
        self.rng = np.random.default_rng(int(seed))

    def apply(self, pts_flu, yaw_rate_rps=0.0):
        """Return degraded (M, 3) float32 array, or None on simulated packet drop."""
        if pts_flu is None or len(pts_flu) == 0:
            return pts_flu
        if self.drop_prob > 0.0 and float(self.rng.random()) < self.drop_prob:
            return None

        pts = np.asarray(pts_flu, dtype=np.float32).copy()
        n = len(pts)

        # 1) Radial Gaussian range noise (MID-360 typical 1-sigma ~ 2-3 cm)
        if self.range_sigma > 0.0:
            r = np.linalg.norm(pts, axis=1, keepdims=True)
            valid = r[:, 0] > 0.25
            if np.any(valid):
                noise = self.rng.normal(0.0, self.range_sigma, size=(int(np.count_nonzero(valid)), 1)).astype(np.float32)
                pts[valid] += (pts[valid] / r[valid]) * noise

        # 2) Yaw-rate scan-duration motion distortion (non-repetitive scan sweep across ~50 ms)
        if abs(float(yaw_rate_rps)) > 0.05 and self.yaw_blur_sec > 0.0:
            dt_arr = self.rng.uniform(-0.5 * self.yaw_blur_sec, 0.5 * self.yaw_blur_sec, size=n).astype(np.float32)
            d_ang = dt_arr * np.float32(yaw_rate_rps)
            ca, sa = np.cos(d_ang), np.sin(d_ang)
            x0, y0 = pts[:, 0].copy(), pts[:, 1].copy()
            pts[:, 0] = ca * x0 - sa * y0
            pts[:, 1] = sa * x0 + ca * y0

        # 3) Sparse sunlight / moisture random outlier fly-points
        if self.outlier_frac > 0.0:
            n_out = max(0, int(round(n * self.outlier_frac)))
            if n_out > 0:
                idx = self.rng.choice(n, size=min(n_out, n), replace=False)
                # Place sparse outliers at safe >1.2m ranges so they stress mapping/filtering, not fake body crashes
                az = self.rng.uniform(-math.pi, math.pi, size=len(idx)).astype(np.float32)
                el = self.rng.uniform(-0.35, 0.55, size=len(idx)).astype(np.float32)
                rr = self.rng.uniform(1.4, 14.0, size=len(idx)).astype(np.float32)
                pts[idx, 0] = rr * np.cos(el) * np.cos(az)
                pts[idx, 1] = rr * np.cos(el) * np.sin(az)
                pts[idx, 2] = rr * np.sin(el)

        return pts


class WindAndActuatorModel:
    """Simulate command latency, 1st-order actuator inertia, and under-canopy forest gusts."""

    def __init__(
        self,
        delay_sec=0.12,
        tau_sec=0.35,
        wind_mean=(0.18, -0.10, 0.0),
        gust_amp=0.32,
        gust_period=9.0,
    ):
        self.delay_sec = max(0.0, float(delay_sec))
        self.tau_sec = max(0.01, float(tau_sec))
        self.wind_mean = np.asarray(wind_mean, dtype=float)
        self.gust_amp = float(gust_amp)
        self.gust_period = max(1.0, float(gust_period))
        self._queue = deque()  # (exec_time, vx, vy, vz, yaw_rate)
        self._vel_state = np.zeros(3, dtype=float)
        self._yaw_state = 0.0
        self._last_t = None

    def step(self, cmd_vx, cmd_vy, cmd_vz, cmd_yaw_rate, now_sec):
        """Push desired command and return delayed, lag-filtered, wind-perturbed velocity command."""
        t = float(now_sec)
        self._queue.append((t + self.delay_sec, float(cmd_vx), float(cmd_vy), float(cmd_vz), float(cmd_yaw_rate)))

        target = (float(cmd_vx), float(cmd_vy), float(cmd_vz), float(cmd_yaw_rate))
        while self._queue and self._queue[0][0] <= t + 1e-6:
            _, vx, vy, vz, yr = self._queue.popleft()
            target = (vx, vy, vz, yr)

        dt = 0.05 if self._last_t is None else min(max(t - self._last_t, 0.005), 0.25)
        self._last_t = t
        alpha = dt / (self.tau_sec + dt)
        tgt_v = np.array([target[0], target[1], target[2]], dtype=float)
        self._vel_state = (1.0 - alpha) * self._vel_state + alpha * tgt_v
        self._yaw_state = (1.0 - alpha) * self._yaw_state + alpha * target[3]

        # Smooth multi-frequency forest gust disturbance (NWU world velocity perturbation)
        w1 = 2.0 * math.pi * t / self.gust_period
        w2 = 2.0 * math.pi * t / (self.gust_period * 0.43)
        gust = np.array(
            [
                self.gust_amp * (0.65 * math.sin(w1) + 0.35 * math.cos(w2)),
                self.gust_amp * (0.65 * math.cos(w1 * 0.8) - 0.35 * math.sin(w2)),
                0.18 * self.gust_amp * math.sin(w2 * 1.1),
            ],
            dtype=float,
        )
        out_v = self._vel_state + self.wind_mean + gust
        return float(out_v[0]), float(out_v[1]), float(out_v[2]), float(self._yaw_state)


class BatteryModel:
    """Realistic multirotor battery endurance tracker with mandatory low-battery RTH trigger."""

    def __init__(self, full_sec=900.0, rth_pct=25.0):
        self.full_sec = max(0.0, float(full_sec))
        self.rth_pct = float(rth_pct)
        self.remaining_sec = self.full_sec
        self._last_t = None

    def update(self, now_sec, speed_mps=0.0, vz_mps=0.0):
        if self.full_sec <= 0.0:
            return 100.0, False
        t = float(now_sec)
        if self._last_t is None:
            self._last_t = t
            return 100.0, False
        dt = min(max(t - self._last_t, 0.0), 1.0)
        self._last_t = t
        # Climb and higher horizontal speed draw extra power
        effort = 1.0 + 0.22 * (float(speed_mps) / 1.5) ** 2 + 0.35 * max(0.0, float(vz_mps))
        self.remaining_sec = max(0.0, self.remaining_sec - dt * effort)
        pct = 100.0 * self.remaining_sec / self.full_sec
        return pct, (pct <= self.rth_pct)
