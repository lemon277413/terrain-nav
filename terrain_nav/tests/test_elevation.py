"""Unit tests for ElevationMap: fusion, time-based decay, step preservation."""

from __future__ import annotations

import numpy as np
import pytest

from terrain_nav.core.mapping.elevation import ElevationMap, ElevationParams

ORIGIN = np.array([-1.0, -1.0])
DIMS = (80, 80)  # 4 m x 4 m at 0.05 m


def make_map(**kw) -> ElevationMap:
    return ElevationMap(ORIGIN, DIMS, ElevationParams(**kw))


def plane_points(xlim=(-0.8, 0.8), ylim=(-0.8, 0.8), zfn=None, step=0.025):
    xs = np.arange(xlim[0], xlim[1], step)
    ys = np.arange(ylim[0], ylim[1], step)
    X, Y = np.meshgrid(xs, ys)
    Z = np.zeros_like(X) if zfn is None else zfn(X, Y)
    return np.column_stack([X.ravel(), Y.ravel(), Z.ravel()])


def rc_of(m: ElevationMap, x: float, y: float) -> tuple[int, int]:
    r, c = m.world_to_cell(np.array([[x, y]]))[0]
    return int(r), int(c)


# --------------------------------------------------------------------------- #
# Fusion
# --------------------------------------------------------------------------- #


def test_single_observation_sets_height():
    m = make_map()
    m.integrate_points(plane_points(zfn=lambda X, Y: np.full_like(X, 0.42)), now_ns=0)
    r, c = rc_of(m, 0.0, 0.0)
    assert m.h[r, c] == pytest.approx(0.42, abs=1e-5)
    assert m.hits[r, c] == 1


def test_repeated_observations_reduce_variance():
    m = make_map()
    rng = np.random.default_rng(7)

    # First look is noisy, so the initial variance sits above the 1e-4 floor.
    noisy = plane_points(step=0.01)
    noisy[:, 2] = 0.3 + rng.uniform(-0.05, 0.05, len(noisy))
    m.integrate_points(noisy, now_ns=0)
    r, c = rc_of(m, 0.0, 0.0)
    v1 = float(m.var[r, c])
    assert v1 > 1.2e-4, "test premise: the first measurement must be noisy"

    clean = plane_points(step=0.01)
    clean[:, 2] = 0.3
    for t in range(1, 6):
        m.integrate_points(clean, now_ns=t * 100_000_000)
    v2 = float(m.var[r, c])
    assert v2 < v1, "consistent observations must tighten the estimate"
    assert m.h[r, c] == pytest.approx(0.3, abs=0.01)
    assert m.hits[r, c] == 6


def test_gate_rejects_non_surface_point():
    m = make_map()
    m.integrate_points(plane_points(zfn=lambda X, Y: np.zeros_like(X)), now_ns=0)
    r, c = rc_of(m, 0.0, 0.0)
    h_before = float(m.h[r, c])

    # A point 0.5 m above the surface is not terrain -> must not move h.
    high = plane_points(zfn=lambda X, Y: np.full_like(X, 0.5))
    m.integrate_points(high, now_ns=1_000_000)
    assert float(m.h[r, c]) == pytest.approx(h_before, abs=1e-6)


def test_gate_accepts_step_heights_up_to_16cm():
    """The 0.30 m gate must let every step up to the 16 cm rating through."""
    for k in (0.08, 0.10, 0.12, 0.15, 0.16):
        m = make_map()
        m.integrate_points(plane_points(zfn=lambda X, Y: np.zeros_like(X)), now_ns=0)
        step = plane_points(zfn=lambda X, Y, k=k: np.where(X >= 0.1, k, np.nan))
        step = step[np.all(np.isfinite(step), axis=1)]
        n = m.integrate_points(step, now_ns=1_000_000)
        assert n > 0, f"step of {k} m was rejected by the gate"


# --------------------------------------------------------------------------- #
# P0-2: step heights must not disappear
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize("k", [0.08, 0.10, 0.12, 0.15, 0.16])
def test_step_height_preserved(k: float):
    m = make_map()
    pts = plane_points(zfn=lambda X, Y, k=k: np.where(X >= 0.0, k, 0.0))
    m.integrate_points(pts, now_ns=0)

    low = rc_of(m, -0.2, 0.0)
    high = rc_of(m, 0.2, 0.0)
    measured = float(m.h[high]) - float(m.h[low])
    assert measured == pytest.approx(k, abs=0.02), f"step {k} m measured as {measured}"

    rise, _ = m.step_rise_and_drop()
    assert np.nanmax(rise) == pytest.approx(k, abs=0.03)


def test_slope_of_ramp_is_recovered():
    angle = np.deg2rad(20.0)
    m = make_map()
    m.integrate_points(plane_points(zfn=lambda X, Y: X * np.tan(angle)), now_ns=0)
    slope = m.slope_deg()
    r, c = rc_of(m, 0.0, 0.0)
    assert np.isfinite(slope[r, c])
    assert slope[r, c] == pytest.approx(20.0, abs=1.0)


# --------------------------------------------------------------------------- #
# P1-15: variance and freshness are independent
# --------------------------------------------------------------------------- #


def test_effective_var_grows_with_time_but_stored_var_does_not():
    m = make_map()
    m.integrate_points(plane_points(zfn=lambda X, Y: np.zeros_like(X)), now_ns=0)
    r, c = rc_of(m, 0.0, 0.0)
    var_stored = float(m.var[r, c])

    v_now = float(m.effective_var(0)[r, c])
    v_later = float(m.effective_var(10_000_000_000)[r, c])  # +10 s
    assert v_later > v_now
    assert float(m.var[r, c]) == pytest.approx(var_stored, abs=1e-9)
    assert int(m.last_update_ns[r, c]) == 0


def test_known_requires_min_hits():
    m = make_map()
    pts = plane_points(zfn=lambda X, Y: np.zeros_like(X))
    m.integrate_points(pts, now_ns=0)
    r, c = rc_of(m, 0.0, 0.0)
    assert not m.known_mask(0)[r, c], "one hit is not enough"
    m.integrate_points(pts, now_ns=100_000_000)
    assert m.known_mask(100_000_000)[r, c]


def test_known_expires_with_freshness():
    m = make_map()
    pts = plane_points(zfn=lambda X, Y: np.zeros_like(X))
    for t in range(3):
        m.integrate_points(pts, now_ns=t * 100_000_000)
    r, c = rc_of(m, 0.0, 0.0)
    now = 200_000_000
    assert m.known_mask(now)[r, c]
    assert not m.known_mask(now + 6_000_000_000)[r, c], "stale cell must revert to unknown"


# --------------------------------------------------------------------------- #
# P0-2: h_pred initialisation
# --------------------------------------------------------------------------- #


def test_h_pred_from_robot_ground_rejects_far_point():
    m = make_map()
    # Suppose the robot stands at z=0. A point 0.5 m above the ground is not
    # terrain and must not initialise the cell.
    far = plane_points(zfn=lambda X, Y: np.full_like(X, 0.5))
    n = m.integrate_points(far, now_ns=0, robot_ground_z=0.0)
    assert n == 0
    assert np.all(m.hits == 0)


def test_nan_h_pred_accepts_all_points():
    m = make_map()
    far = plane_points(zfn=lambda X, Y: np.full_like(X, 0.5))
    n = m.integrate_points(far, now_ns=0, robot_ground_z=np.nan)
    assert n > 0
