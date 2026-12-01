"""Pose estimation with an explicit quality gate.

``pos_body`` has an UNDOCUMENTED reference frame, so it is never trusted by
default. Three sources live behind one interface and each must earn its trust:

* ``SdkPose``       -- wraps the raw telemetry. Low confidence until T1-T6 pass.
* ``DeadReckoning`` -- IMU yaw rate + body velocity integration. Short-term only.
* ``MapICP``        -- aligns the current cloud to the local elevation surface.

MapICP is OPTIONAL and gated (plan v3 §16 R10): it must report convergence, and
a poor fit is rejected rather than applied. A rejected fit leaves the prediction
in place and lowers confidence.

There are no published drift numbers for any of these on this robot. Do not
quote one.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy.spatial import cKDTree

from terrain_nav.core.types import PoseEstimate, RawTelemetry


@dataclass(frozen=True)
class ICPConfig:
    max_iterations: int = 30
    max_correspondence_m: float = 0.35
    trim_percentile: float = 0.80  # ignore the worst 20% of correspondences
    convergence_translation_m: float = 1e-3
    convergence_rotation_rad: float = float(np.deg2rad(0.1))

    # Quality gate — a fit that violates any of these is REJECTED.
    min_inlier_ratio: float = 0.60
    max_rms_m: float = 0.10
    max_translation_jump_m: float = 0.50
    max_rotation_jump_rad: float = float(np.deg2rad(20.0))


@dataclass
class ICPResult:
    valid: bool
    transform_xyyaw: np.ndarray  # (3,) correction in the parent frame
    inlier_ratio: float
    rms_m: float
    iterations: int
    reason: str = ""


def _rot2(yaw: float) -> np.ndarray:
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


def _best_fit_2d(
    src: np.ndarray,
    dst: np.ndarray,
    weights: np.ndarray | None = None,
) -> tuple[np.ndarray, float, np.ndarray]:
    """Weighted yaw + translation fit.

    Weights enter the CENTROIDS. Scaling the coordinates by the weights would
    perturb the rotation estimate -- a rigid fit is not a least-squares problem
    in the scaled coordinates.
    """
    src = np.asarray(src, float)
    dst = np.asarray(dst, float)
    if weights is None:
        w = np.ones(len(src), float)
    else:
        w = np.asarray(weights, float)
    wsum = float(np.sum(w))
    if wsum <= 0:
        return np.zeros(3), np.inf, src
    sc = np.sum(src * w[:, None], axis=0) / wsum
    dc = np.sum(dst * w[:, None], axis=0) / wsum
    s0 = src - sc
    d0 = dst - dc
    num = float(np.sum(w * (s0[:, 0] * d0[:, 1] - s0[:, 1] * d0[:, 0])))
    den = float(np.sum(w * (s0[:, 0] * d0[:, 0] + s0[:, 1] * d0[:, 1])))
    yaw = float(np.arctan2(num, den))
    t = dc - _rot2(yaw) @ sc
    residual = (_rot2(yaw) @ src.T).T + t
    rms = float(np.sqrt(np.mean(np.sum((residual - dst) ** 2, axis=1))))
    return np.array([t[0], t[1], yaw]), rms, residual


class MapICP:
    """Point-to-point ICP of a cloud against map cell centres.

    The map is represented as cell centres with a known height. The z residual
    does not enter the 2-D solve; it only down-weights mismatched pairs, which
    keeps the fit from being dragged by points that belong to a different
    surface (a step edge, a bar).
    """

    def __init__(self, cfg: ICPConfig | None = None) -> None:
        self.cfg = cfg or ICPConfig()
        self._tree: cKDTree | None = None
        self._pts: np.ndarray | None = None

    def set_map(self, centres_xyz: np.ndarray) -> None:
        pts = np.atleast_2d(np.asarray(centres_xyz, float))
        pts = pts[np.all(np.isfinite(pts), axis=1)]
        self._pts = pts
        self._tree = cKDTree(pts[:, :2]) if len(pts) >= 3 else None

    def align(
        self,
        points_world: np.ndarray,
        prior_xyyaw: np.ndarray,
    ) -> ICPResult:
        if self._tree is None or self._pts is None:
            return ICPResult(False, np.zeros(3), 0.0, np.inf, 0, "empty map")

        pts = np.atleast_2d(np.asarray(points_world, float))
        pts = pts[np.all(np.isfinite(pts), axis=1)]
        if len(pts) < 10:
            return ICPResult(False, np.zeros(3), 0.0, np.inf, 0, "too few points")

        pose = np.asarray(prior_xyyaw, float).copy()  # x, y, yaw
        prev = pose.copy()

        for it in range(1, self.cfg.max_iterations + 1):
            R = _rot2(pose[2])
            src = (R @ pts[:, :2].T).T + pose[:2]
            dist, idx = self._tree.query(src)
            ok = np.isfinite(dist) & (dist < self.cfg.max_correspondence_m)
            if np.count_nonzero(ok) < 10:
                return ICPResult(False, np.zeros(3), 0.0, np.inf, it, "no correspondences")

            # Trim by distance and down-weight height mismatches.
            thr = np.quantile(dist[ok], self.cfg.trim_percentile)
            ok &= dist <= thr
            dz = np.abs(pts[:, 2] - self._pts[idx, 2])
            w = 1.0 / (1.0 + dz / 0.10)
            sel = np.nonzero(ok)[0]
            if len(sel) < 10:
                return ICPResult(False, np.zeros(3), 0.0, np.inf, it, "trimmed too far")

            delta, rms, _ = _best_fit_2d(src[sel], self._pts[idx[sel], :2], w[sel])
            pose = pose + delta
            if (
                np.linalg.norm(delta[:2]) < self.cfg.convergence_translation_m
                and abs(delta[2]) < self.cfg.convergence_rotation_rad
            ):
                break

        # Final quality assessment at the converged pose.
        R = _rot2(pose[2])
        src = (R @ pts[:, :2].T).T + pose[:2]
        dist, idx = self._tree.query(src)
        ok = np.isfinite(dist) & (dist < self.cfg.max_correspondence_m)
        inlier_ratio = float(np.count_nonzero(ok) / len(pts))
        rms = float(np.sqrt(np.mean(dist[ok] ** 2))) if np.any(ok) else np.inf

        correction = pose - np.asarray(prior_xyyaw, float)
        reason = ""
        valid = True
        if inlier_ratio < self.cfg.min_inlier_ratio:
            valid, reason = False, f"inlier_ratio {inlier_ratio:.2f}"
        elif rms > self.cfg.max_rms_m:
            valid, reason = False, f"rms {rms:.3f}"
        elif np.linalg.norm(correction[:2]) > self.cfg.max_translation_jump_m:
            valid, reason = False, f"translation jump {np.linalg.norm(correction[:2]):.2f}"
        elif abs(correction[2]) > self.cfg.max_rotation_jump_rad:
            valid, reason = False, f"rotation jump {np.degrees(correction[2]):.1f}deg"

        return ICPResult(valid, correction, inlier_ratio, rms, it, reason)


@dataclass
class PoseEstimatorConfig:
    map_icp_enabled: bool = False  # OPTIONAL module; off until measured
    confidence_decay_per_s: float = 0.5
    confidence_gain_per_fix: float = 0.4


class PoseEstimator:
    """Fuses a short-term prediction with an optional ICP correction."""

    def __init__(self, cfg: PoseEstimatorConfig | None = None, icp: MapICP | None = None) -> None:
        self.cfg = cfg or PoseEstimatorConfig()
        self.icp = icp
        self._pose = np.zeros(3)
        self._confidence = 0.0
        self._last_ns: int | None = None
        self.consecutive_failures = 0

    @property
    def confidence(self) -> float:
        return self._confidence

    def reset(self, xyyaw: np.ndarray) -> None:
        self._pose = np.asarray(xyyaw, float).copy()
        self._confidence = 1.0
        self._last_ns = None
        self.consecutive_failures = 0

    def predict(self, telemetry: RawTelemetry, dt_s: float) -> np.ndarray:
        """Dead reckoning from body-frame velocity and yaw rate."""
        if telemetry.vel_body is None:
            return self._pose
        v = np.asarray(telemetry.vel_body, float)
        yaw = float(self._pose[2])
        c, s = np.cos(yaw), np.sin(yaw)
        self._pose[0] += (c * v[0] - s * v[1]) * dt_s
        self._pose[1] += (s * v[0] + c * v[1]) * dt_s
        if telemetry.omega_body is not None:
            self._pose[2] += float(np.asarray(telemetry.omega_body)[2]) * dt_s
        self._confidence = max(0.0, self._confidence - self.cfg.confidence_decay_per_s * dt_s)
        return self._pose

    def correct(self, points_world: np.ndarray) -> PoseEstimate:
        st = self._make_estimate(0, "dead_reckoning", True)
        if not self.cfg.map_icp_enabled or self.icp is None:
            return st
        res = self.icp.align(points_world, self._pose)
        if res.valid:
            self._pose = self._pose + res.transform_xyyaw
            self._confidence = min(1.0, self._confidence + self.cfg.confidence_gain_per_fix)
            self.consecutive_failures = 0
            return self._make_estimate(0, "map_icp", True)
        self.consecutive_failures += 1
        # A rejected fix is not applied. Repeated failures mean the pose is not
        # trustworthy any more.
        valid = self.consecutive_failures < 3
        self._confidence = max(0.0, self._confidence - 0.2)
        return self._make_estimate(0, "dead_reckoning", valid)

    def _make_estimate(self, stamp_ns: int, source: str, valid: bool) -> PoseEstimate:
        yaw = float(self._pose[2])
        half = yaw / 2.0
        quat = np.array([np.cos(half), 0.0, 0.0, np.sin(half)])
        return PoseEstimate(
            stamp_ns=stamp_ns,
            position=np.array([self._pose[0], self._pose[1], 0.0]),
            quat_wxyz=quat,
            covariance=np.eye(3) * (1.0 - self._confidence) ** 2,
            confidence=self._confidence,
            source=source,
            valid=valid,
        )
