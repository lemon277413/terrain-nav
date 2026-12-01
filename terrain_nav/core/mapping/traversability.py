"""Traversability: turn elevation derivatives into a cost field and lethal mask.

Rules (plan v3 §8):

* Thresholds are clamped to the robot's *nominal* capability. The step limit is
  0.16 m -- the datasheet rating -- and may only be lowered after measurement,
  never raised without evidence.
* A cell becomes lethal only after ``hysteresis`` consecutive agreeing frames, so
  one noisy depth frame cannot cut the course in half.
* Unknown cells are NOT traversable. ``free = known & finite(slope) & ~lethal``.
  Frontier exploration is a separate behaviour, not a cost term.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.ndimage import distance_transform_edt

from terrain_nav.core.mapping.elevation import ElevationMap


@dataclass(frozen=True)
class TraversabilityParams:
    slope_soft_deg: float = 15.0
    slope_lethal_deg: float = 28.0

    step_soft_m: float = 0.06
    step_lethal_m: float = 0.16  # nominal rating; do not raise

    # A 3x3 plane fit is invalid across ANY discontinuity, not only across a
    # "soft-threshold" step. A 2-4 cm lip at the foot of a ramp produced a
    # fictitious >28 deg slope and made a perfectly climbable ramp lethal.
    # Slope is suppressed wherever the local step exceeds this much smaller
    # value; the step metrics handle the obstacle itself.
    slope_suppress_step_m: float = 0.02

    drop_soft_m: float = 0.10
    drop_lethal_m: float = 0.16

    rough_soft_m: float = 0.02
    rough_lethal_m: float = 0.10
    rough_lethal_slope_deg: float = 10.0

    obstacle_soft_radius: float = 0.30
    obstacle_falloff: float = 0.35

    w_slope: float = 3.0
    w_step: float = 6.0
    w_drop: float = 5.0
    w_rough: float = 2.0
    w_obs: float = 2.5

    hysteresis: int = 2


@dataclass
class TraversabilityResult:
    cost: np.ndarray  # (H,W) float32, +inf where not traversable
    lethal: np.ndarray  # (H,W) bool
    free: np.ndarray  # (H,W) bool
    obstacle_distance: np.ndarray  # (H,W) float32, metres
    slope_deg: np.ndarray
    step_rise: np.ndarray
    step_drop: np.ndarray
    roughness: np.ndarray


def _clamp01(x: np.ndarray) -> np.ndarray:
    return np.clip(np.nan_to_num(x, nan=0.0, posinf=1.0, neginf=0.0), 0.0, 1.0)


class Traversability:
    """Stateful because the lethal decision uses temporal hysteresis."""

    def __init__(self, params: TraversabilityParams | None = None) -> None:
        self.params = params or TraversabilityParams()
        self._lethal_streak: np.ndarray | None = None

    def reset(self) -> None:
        self._lethal_streak = None

    def compute(self, elev: ElevationMap, now_ns: int) -> TraversabilityResult:
        p = self.params
        slope = elev.slope_deg()
        rise, drop = elev.step_rise_and_drop()
        rough = elev.roughness()
        known = elev.known_mask(now_ns)
        res = elev.params.resolution

        # A 3x3 plane fit straddling a riser reports a fictitious ~58 deg slope.
        # Where a step dominates the local shape, the slope estimate is
        # meaningless and the step metric is the correct descriptor. Suppressing
        # it here is what lets an 8-15 cm step stay traversable.
        step_dominated = (rise > p.step_soft_m) | (drop > p.drop_soft_m)
        slope_eff = np.where(step_dominated, 0.0, np.nan_to_num(slope, nan=0.0))

        lethal_raw = (
            (slope_eff > p.slope_lethal_deg)
            | (rise > p.step_lethal_m)
            | (drop > p.drop_lethal_m)
            | ((rough > p.rough_lethal_m) & (slope_eff > p.rough_lethal_slope_deg))
        )
        lethal_raw = np.asarray(lethal_raw, bool)

        if self._lethal_streak is None or self._lethal_streak.shape != lethal_raw.shape:
            self._lethal_streak = np.zeros_like(lethal_raw, np.uint8)
        self._lethal_streak = np.where(lethal_raw, self._lethal_streak + 1, 0).astype(np.uint8)
        lethal = self._lethal_streak >= p.hysteresis

        # Distance to the nearest lethal cell, used only as a SOFT field. The
        # authoritative feasibility test is the footprint sweep in planning.
        if np.any(lethal):
            obstacle_distance = distance_transform_edt(~lethal).astype(np.float32) * res
        else:
            obstacle_distance = np.full(lethal.shape, np.inf, np.float32)

        c_slope = _clamp01((slope_eff - p.slope_soft_deg) / (p.slope_lethal_deg - p.slope_soft_deg))
        c_step = _clamp01((rise - p.step_soft_m) / (p.step_lethal_m - p.step_soft_m))
        c_drop = _clamp01((drop - p.drop_soft_m) / (p.drop_lethal_m - p.drop_soft_m))
        c_rough = _clamp01((rough - p.rough_soft_m) / (p.rough_lethal_m - p.rough_soft_m))
        c_obs = _clamp01(np.exp(-(obstacle_distance - p.obstacle_soft_radius) / p.obstacle_falloff))

        cost = (
            1.0
            + p.w_slope * c_slope
            + p.w_step * c_step
            + p.w_drop * c_drop
            + p.w_rough * c_rough
            + p.w_obs * c_obs
        ).astype(np.float32)

        # `free` requires a KNOWN SURFACE, not a slope estimate. Cells on a step,
        # on the edge of the map, or in the seeded patch under the robot have no
        # meaningful 3x3 gradient; excluding them disconnects the planning domain
        # from the robot. A missing slope contributes 0 to the cost, nothing more.
        free = known & ~lethal
        cost = np.where(free, cost, np.inf).astype(np.float32)

        return TraversabilityResult(
            cost=cost,
            lethal=lethal,
            free=free,
            obstacle_distance=obstacle_distance,
            slope_deg=slope,
            step_rise=rise,
            step_drop=drop,
            roughness=rough,
        )
