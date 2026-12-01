"""Speed profile with explicitly defined components (plan v3 §10).

    v_curv(s)    = sqrt(a_lat_max / |kappa|)
    v_terrain(s) = v_ref * (1 - 0.70*slope/28) * (1 - 0.80*step/0.16) * (1 - 0.50*rough/0.10)
    v_cap(s)     = min over active categories
    v_safety(s)  = largest v such that d_free_ahead >= d_brake(v)
    v_raw        = min(v_curv, v_terrain, v_cap, v_safety)
    v            = 0 if v_raw < v_stop_threshold else v_raw

``v_stop_threshold`` is an ASSUMPTION (0.12 m/s), not an official capability.
Below it the robot either stops or keeps walking; it must not creep.

There is deliberately NO lower clamp that could override a safety cap.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class SpeedParams:
    v_ref: float = 1.0  # m/s
    a_lat_max: float = 0.6  # m/s^2

    v_cap_straight: float = 1.00
    v_cap_near_obstacle: float = 0.45
    v_cap_slope: float = 0.35
    v_cap_step: float = 0.20
    v_cap_unknown: float = 0.35
    v_cap_crouch: float = 0.20

    near_obstacle_distance: float = 1.26  # end of the soft exponential field

    a_acc: float = 0.8  # m/s^2
    a_dec: float = 1.2  # m/s^2
    t_lat: float = 0.30  # s, ASSUMPTION pending measurement
    d_margin: float = 0.30  # m

    v_stop_threshold: float = 0.12  # ASSUMPTION
    v_min_abs: float = 1e-3


def v_curvature(kappa: np.ndarray, p: SpeedParams) -> np.ndarray:
    k = np.maximum(np.abs(np.asarray(kappa, float)), 1e-3)
    return np.sqrt(p.a_lat_max / k)


def v_terrain(
    slope_deg: np.ndarray,
    step_m: np.ndarray,
    rough_m: np.ndarray,
    p: SpeedParams,
    *,
    slope_lethal_deg: float = 28.0,
    step_lethal_m: float = 0.16,
    rough_lethal_m: float = 0.10,
) -> np.ndarray:
    s = np.clip(np.nan_to_num(slope_deg, nan=0.0) / slope_lethal_deg, 0.0, 1.0)
    t = np.clip(np.nan_to_num(step_m, nan=0.0) / step_lethal_m, 0.0, 1.0)
    r = np.clip(np.nan_to_num(rough_m, nan=0.0) / rough_lethal_m, 0.0, 1.0)
    return p.v_ref * (1.0 - 0.70 * s) * (1.0 - 0.80 * t) * (1.0 - 0.50 * r)


def v_cap(
    *,
    near_obstacle: np.ndarray,
    on_slope: np.ndarray,
    on_step: np.ndarray,
    unknown: np.ndarray,
    crouch: np.ndarray,
    p: SpeedParams,
) -> np.ndarray:
    shape = np.broadcast(
        near_obstacle, on_slope, on_step, unknown, crouch
    ).shape
    v = np.full(shape, p.v_cap_straight, float)
    v = np.where(near_obstacle, np.minimum(v, p.v_cap_near_obstacle), v)
    v = np.where(on_slope, np.minimum(v, p.v_cap_slope), v)
    v = np.where(on_step, np.minimum(v, p.v_cap_step), v)
    v = np.where(unknown, np.minimum(v, p.v_cap_unknown), v)
    v = np.where(crouch, np.minimum(v, p.v_cap_crouch), v)
    return v


def d_brake(v: np.ndarray, p: SpeedParams) -> np.ndarray:
    v = np.asarray(v, float)
    return v * v / (2.0 * p.a_dec) + v * p.t_lat + p.d_margin


def v_safety(d_free_ahead: np.ndarray, p: SpeedParams) -> np.ndarray:
    """Largest v whose braking distance fits in the known-free run ahead."""
    d = np.asarray(d_free_ahead, float)
    # v^2/(2a) + v*t + m = d  ->  v = -a*t + sqrt((a*t)^2 + 2a(d-m))
    disc = (p.a_dec * p.t_lat) ** 2 + 2.0 * p.a_dec * np.maximum(d - p.d_margin, 0.0)
    v = -p.a_dec * p.t_lat + np.sqrt(np.maximum(disc, 0.0))
    v = np.where(d <= p.d_margin, 0.0, v)
    return np.maximum(v, 0.0)


def compose(
    v_curv: np.ndarray,
    v_terr: np.ndarray,
    v_c: np.ndarray,
    v_safe: np.ndarray,
    p: SpeedParams,
    *,
    lethal: np.ndarray | None = None,
    safety_stop: np.ndarray | bool | None = None,
) -> np.ndarray:
    v = np.minimum(np.minimum(v_curv, v_terr), np.minimum(v_c, v_safe))
    if lethal is not None:
        v = np.where(lethal, 0.0, v)
    if safety_stop is not None:
        v = np.where(safety_stop, 0.0, v)
    # No lower clamp: below the threshold we stop, we do not creep.
    return np.where(v < p.v_stop_threshold, 0.0, v)


def apply_accel_limits(v: np.ndarray, ds: np.ndarray, p: SpeedParams) -> np.ndarray:
    """Forward/backward pass so the profile is dynamically feasible."""
    v = np.asarray(v, float).copy()
    ds = np.asarray(ds, float).copy()
    if len(v) < 2:
        return v
    ds = np.maximum(ds, p.v_min_abs)
    # forward: acceleration limit
    for i in range(1, len(v)):
        v[i] = min(v[i], np.sqrt(v[i - 1] ** 2 + 2.0 * p.a_acc * ds[i]))
    # backward: deceleration limit
    for i in range(len(v) - 2, -1, -1):
        v[i] = min(v[i], np.sqrt(v[i + 1] ** 2 + 2.0 * p.a_dec * ds[i]))
    return v
