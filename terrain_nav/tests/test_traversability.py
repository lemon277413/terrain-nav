"""Unit tests for traversability thresholds, hysteresis and the free-space domain."""

from __future__ import annotations

import numpy as np
import pytest

from terrain_nav.core.mapping.elevation import ElevationMap, ElevationParams
from terrain_nav.core.mapping.traversability import Traversability, TraversabilityParams

ORIGIN = np.array([-1.0, -1.0])
DIMS = (80, 80)  # 4 m x 4 m at 0.05 m


def points(zfn, step=0.025):
    xs = np.arange(-0.8, 0.8, step)
    ys = np.arange(-0.8, 0.8, step)
    X, Y = np.meshgrid(xs, ys)
    Z = zfn(X, Y)
    return np.column_stack([X.ravel(), Y.ravel(), Z.ravel()])


def build(zfn, hits: int = 2) -> ElevationMap:
    m = ElevationMap(ORIGIN, DIMS, ElevationParams())
    pts = points(zfn)
    for t in range(hits):
        m.integrate_points(pts, now_ns=t * 100_000_000)
    return m


def rc_of(m: ElevationMap, x: float, y: float) -> tuple[int, int]:
    r, c = m.world_to_cell(np.array([[x, y]]))[0]
    return int(r), int(c)


def test_flat_is_free_and_cheap():
    m = build(lambda X, Y: np.zeros_like(X))
    tr = Traversability().compute(m, 200_000_000)
    r, c = rc_of(m, 0.0, 0.0)
    assert tr.free[r, c]
    assert not tr.lethal[r, c]
    assert tr.cost[r, c] == pytest.approx(1.0, abs=0.05)


def test_unknown_is_not_free():
    m = build(lambda X, Y: np.zeros_like(X))
    tr = Traversability().compute(m, 200_000_000)
    r, c = rc_of(m, 1.5, 1.5)  # outside the observed patch
    assert not m.known_mask(200_000_000)[r, c]
    assert not tr.free[r, c]
    assert np.isinf(tr.cost[r, c])


def test_slope_needs_two_frames_to_become_lethal():
    angle = np.deg2rad(30.0)
    m = build(lambda X, Y: X * np.tan(angle))
    tr = Traversability()
    r, c = rc_of(m, 0.0, 0.0)

    first = tr.compute(m, 200_000_000)
    assert first.slope_deg[r, c] > 28.0
    assert not first.lethal[r, c], "a single frame must not make a cell lethal"

    second = tr.compute(m, 300_000_000)
    assert second.lethal[r, c], "two agreeing frames must make it lethal"
    assert not second.free[r, c]


def test_hysteresis_resets_when_evidence_clears():
    angle = np.deg2rad(30.0)
    m = build(lambda X, Y: X * np.tan(angle))
    tr = Traversability()
    r, c = rc_of(m, 0.0, 0.0)

    tr.compute(m, 200_000_000)
    flat = build(lambda X, Y: np.zeros_like(X))
    tr.compute(flat, 300_000_000)
    out = tr.compute(flat, 400_000_000)
    assert not out.lethal[r, c]


@pytest.mark.parametrize("k", [0.08, 0.10, 0.12, 0.15])
def test_step_below_rating_is_traversable_but_costs_more(k: float):
    m = build(lambda X, Y, k=k: np.where(X >= 0.0, k, 0.0))
    tr = Traversability()
    tr.compute(m, 200_000_000)
    out = tr.compute(m, 300_000_000)
    r, c = rc_of(m, -0.025, 0.0)  # the cell immediately before the riser
    assert out.step_rise[r, c] == pytest.approx(k, abs=0.02)
    assert not out.lethal[r, c], f"{k} m is within the 0.16 m rating"
    assert out.cost[r, c] > 1.2, "steps must be penalised even when passable"


def test_step_above_rating_is_lethal():
    m = build(lambda X, Y: np.where(X >= 0.0, 0.17, 0.0))
    tr = Traversability()
    tr.compute(m, 200_000_000)
    out = tr.compute(m, 300_000_000)
    r, c = rc_of(m, -0.025, 0.0)  # the cell immediately before the 0.17 m riser
    assert out.step_rise[r, c] > 0.16
    assert out.lethal[r, c]
    assert not out.free[r, c]


def test_cost_increases_with_slope():
    low = build(lambda X, Y: X * np.tan(np.deg2rad(10.0)))
    high = build(lambda X, Y: X * np.tan(np.deg2rad(25.0)))
    tr = Traversability()
    r, c = rc_of(low, 0.0, 0.0)
    c_low = tr.compute(low, 200_000_000).cost[r, c]
    c_high = tr.compute(high, 300_000_000).cost[r, c]
    assert c_high > c_low


def test_lethal_step_threshold_never_exceeds_nominal():
    """Guard against someone 'helpfully' raising the rating."""
    p = TraversabilityParams()
    assert p.step_lethal_m <= 0.16 + 1e-9
    assert p.drop_lethal_m <= 0.16 + 1e-9
