"""Unit tests for the log-odds occupancy model and DDA ray casting (plan v3 §6.3)."""

from __future__ import annotations

import numpy as np
import pytest

from terrain_nav.core.mapping.occupancy import (
    LogOddsParams,
    OccupancyGrid,
    logit,
    sigmoid,
)

P = LogOddsParams()


def make_grid() -> OccupancyGrid:
    return OccupancyGrid(
        resolution=0.10,
        origin_xyz=np.array([-5.0, -5.0, 0.0]),
        dims=(100, 100, 10),
        params=P,
    )


# --------------------------------------------------------------------------- #
# logit / sigmoid sanity
# --------------------------------------------------------------------------- #


def test_logit_prior_is_zero():
    assert logit(0.5) == pytest.approx(0.0, abs=1e-12)


def test_logit_signs():
    assert P.l_hit > 0, "a hit must increase occupancy"
    assert P.l_miss < 0, "a miss must decrease occupancy"
    assert P.l_min < 0 < P.l_max


def test_sigmoid_inverse():
    for p in (0.1, 0.25, 0.5, 0.75, 0.9):
        assert float(sigmoid(logit(p))) == pytest.approx(p, abs=1e-9)


# --------------------------------------------------------------------------- #
# P0-1: hit / miss / no observation
# --------------------------------------------------------------------------- #


def test_hit_increases_monotonically_and_saturates():
    grid = make_grid()
    idx = (10, 10, 5)
    probs = []
    for _ in range(10):
        grid.update_hit(idx)
        probs.append(grid.probability(idx))
    probs = np.array(probs)
    assert np.all(np.diff(probs) >= 0), "hits must never lower occupancy"
    assert np.any(np.diff(probs) > 0), "hits must raise occupancy below saturation"
    assert probs[-1] == pytest.approx(float(sigmoid(P.l_max)), abs=1e-6)
    assert probs[-1] > 0.9


def test_miss_decreases_monotonically_and_saturates():
    grid = make_grid()
    idx = (10, 10, 5)
    probs = []
    for _ in range(10):
        grid.update_miss(idx)
        probs.append(grid.probability(idx))
    probs = np.array(probs)
    assert np.all(np.diff(probs) <= 0), "misses must never raise occupancy"
    assert np.any(np.diff(probs) < 0), "misses must lower occupancy above saturation"
    assert probs[-1] == pytest.approx(float(sigmoid(P.l_min)), abs=1e-6)
    assert probs[-1] < 0.2


def test_miss_direction_regression():
    """v2 subtracted logit(p_miss); because logit(0.4) < 0 this RAISED occupancy."""
    grid = make_grid()
    idx = (20, 20, 5)
    before = grid.probability(idx)
    grid.update_miss(idx)
    after = grid.probability(idx)
    assert after < before, "miss must lower occupancy probability, not raise it"
    # And the raise-by-subtraction bug would have produced the opposite:
    assert float(sigmoid(0.0 - P.l_miss)) > 0.5


def test_no_observation_decays_toward_prior():
    grid = make_grid()
    idx = (30, 30, 5)
    grid.logodds[idx] = 2.0
    grid.decay(100.0)
    assert float(grid.logodds[idx]) == pytest.approx(2.0 * np.exp(-1.0), rel=1e-5)
    grid.decay(10_000.0)
    assert float(grid.logodds[idx]) == pytest.approx(0.0, abs=1e-6)


def test_clamp_upper_lower():
    grid = make_grid()
    idx = (40, 40, 5)
    for _ in range(1000):
        grid.update_hit(idx)
    assert float(grid.logodds[idx]) == pytest.approx(P.l_max, abs=1e-6)

    idx2 = (41, 40, 5)
    for _ in range(1000):
        grid.update_miss(idx2)
    assert float(grid.logodds[idx2]) == pytest.approx(P.l_min, abs=1e-6)


def test_decay_never_escapes_clamp():
    grid = make_grid()
    grid.logodds[0, 0, 0] = P.l_max
    grid.decay(1e6)
    assert P.l_min - 1e-6 <= float(grid.logodds[0, 0, 0]) <= P.l_max + 1e-6


# --------------------------------------------------------------------------- #
# P1-8: ray casting
# --------------------------------------------------------------------------- #


def test_ray_marks_free_then_occupied():
    grid = make_grid()
    origin = np.array([0.0, 0.0, 0.5])
    # The grid spans x in [-5, 5); x = 5.0 would fall outside, so stop at 4.0.
    endpoint = np.array([4.0, 0.0, 0.5])
    assert grid.integrate_ray(origin, endpoint, min_range=0.1, max_range=6.0)

    def p(ix: int) -> float:
        return float(sigmoid(grid.logodds[ix, 50, 5]))

    start = grid.world_to_voxel(origin)[0]
    end = grid.world_to_voxel(endpoint)[0]
    assert start[0] < end[0]

    # Cells strictly between start and end are free. One miss already yields
    # p = sigmoid(logit(0.4)) = 0.40, so the bound is 0.41, not 0.35.
    for ix in range(start[0] + 1, end[0]):
        assert p(ix) < 0.41, f"voxel {ix} should be carved free"
    # The endpoint voxel is occupied.
    assert p(end[0]) > 0.65
    # Beyond the endpoint remains unknown (prior 0.5).
    assert p(end[0] + 3) == pytest.approx(0.5, abs=1e-6)


def test_invalid_ray_does_not_carve():
    grid = make_grid()
    origin = np.array([0.0, 0.0, 0.5])
    before = grid.logodds.copy()

    assert not grid.integrate_ray(origin, np.array([np.nan, 0.0, 0.5]))
    assert not grid.integrate_ray(origin, np.array([0.05, 0.0, 0.5]), min_range=0.1)  # too close
    assert not grid.integrate_ray(origin, np.array([50.0, 0.0, 0.5]), max_range=6.0)  # too far

    assert np.array_equal(grid.logodds, before), "invalid returns must not modify the grid"
    assert grid.no_return_count == 3


def test_occlusion_preserved_beyond_endpoint():
    grid = make_grid()
    origin = np.array([0.0, 0.0, 0.5])
    wall = np.array([2.0, 0.0, 0.5])
    grid.integrate_ray(origin, wall)

    end = grid.world_to_voxel(wall)[0]
    # Everything past the wall stays at the prior.
    for ix in range(end[0] + 1, end[0] + 10):
        assert float(sigmoid(grid.logodds[ix, end[1], end[2]])) == pytest.approx(0.5, abs=1e-6)


def test_integrate_points_skips_non_finite():
    grid = make_grid()
    origin = np.array([0.0, 0.0, 0.5])
    pts = np.array([[1.0, 0.0, 0.5], [np.nan, 0.0, 0.5], [np.inf, 1.0, 0.5]])
    grid.integrate_points(origin, pts, max_points=100)
    # Only the valid point was cast.
    assert grid.ray_count == 1


# --------------------------------------------------------------------------- #
# free intervals
# --------------------------------------------------------------------------- #


def test_free_intervals_detects_gap_below_bar():
    grid = make_grid()
    xy = np.array([0.0, 0.0])
    # carve a free column, then place an occupied voxel at z=0.6
    ix, iy = grid.world_to_voxel(np.array([[0.0, 0.0, 0.0]]))[0][:2]
    # A real column is carved by many rays, not one; 5 misses saturate to p=0.12.
    for iz in range(grid.dims[2]):
        for _ in range(5):
            grid.update_miss((int(ix), int(iy), iz))
    iz_bar = int(round((0.5 - grid.origin[2]) / grid.resolution))  # z = 0.5 .. 0.6
    for _ in range(10):
        grid.update_hit((int(ix), int(iy), iz_bar))

    intervals = grid.free_intervals(xy, z_min=0.0, z_max=1.0)
    assert len(intervals) >= 1
    # Free space must exist *below* the bar: that is exactly what distinguishes
    # a bar (passable if the robot is short enough) from a wall (never passable).
    assert any(start <= 0.05 and end >= 0.45 for start, end in intervals)
    # And free space above it, otherwise it is a wall.
    assert any(start >= 0.55 for start, end in intervals)
