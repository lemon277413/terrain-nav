"""Unit tests for the gridded footprint, swept-volume check, and 3D clearance."""

from __future__ import annotations

import numpy as np
import pytest

from terrain_nav.core.mapping.occupancy import LogOddsParams, OccupancyGrid
from terrain_nav.core.planning.footprint import (
    Footprint,
    FootprintSpec,
    ground_grid_from_elevation,
)

SPEC = FootprintSpec(length=0.75, width=0.40, margin=0.05, cell_size=0.10, n_headings=72)


def fp() -> Footprint:
    return Footprint(SPEC)


# --------------------------------------------------------------------------- #
# masks
# --------------------------------------------------------------------------- #


def test_all_headings_have_masks():
    f = fp()
    assert len(f._masks) == 72
    sizes = {len(m) for m in f._masks}
    assert min(sizes) > 20, "mask must be filled, not a sparse perimeter"
    # A 0.85 x 0.50 m rectangle at 0.10 m is at most 9 x 5 = 45 cells.
    assert max(sizes) <= 45


def test_heading_wraps():
    f = fp()
    assert f.heading_index(0.0) == f.heading_index(2 * np.pi)
    assert f.heading_index(np.pi / 2) == 18


# --------------------------------------------------------------------------- #
# clearance checks
# --------------------------------------------------------------------------- #


def test_flat_high_clearance_is_free():
    clearance = np.full((30, 30), 1.0, np.float32)
    assert fp().is_free(clearance, (15, 15), 0.0, height=0.60)


def test_low_clearance_is_rejected():
    clearance = np.full((30, 30), 0.30, np.float32)
    assert not fp().is_free(clearance, (15, 15), 0.0, height=0.60)


def test_unknown_clearance_is_rejected():
    clearance = np.full((30, 30), 1.0, np.float32)
    clearance[15, 15] = np.nan
    assert not fp().is_free(clearance, (15, 15), 0.0, height=0.60)


def test_out_of_bounds_is_rejected():
    clearance = np.full((30, 30), 1.0, np.float32)
    assert not fp().is_free(clearance, (0, 0), 0.0, height=0.60)


def test_heading_matters_in_a_narrow_corridor():
    clearance = np.full((30, 30), 1.0, np.float32)
    clearance[:, 9:11] = 0.0  # wall running along x
    rc = (15, 6)

    assert fp().is_free(clearance, rc, yaw=0.0, height=0.6), "body length along x fits"
    assert not fp().is_free(clearance, rc, yaw=np.pi / 2, height=0.6), (
        "turning broadside must hit the wall"
    )


# --------------------------------------------------------------------------- #
# swept volume
# --------------------------------------------------------------------------- #


def test_sweep_catches_mid_segment_obstacle():
    clearance = np.full((30, 30), 1.0, np.float32)
    clearance[15, 10] = 0.0  # a single bad cell between the endpoints
    path = np.array([[15, 5], [15, 15]])
    yaws = np.array([0.0, 0.0])
    assert not fp().sweep_free(clearance, path, yaws, height=0.6, max_step_cells=0.2)


def test_sweep_passes_clear_path():
    clearance = np.full((30, 30), 1.0, np.float32)
    path = np.array([[15, 5], [15, 15], [20, 15]])
    yaws = np.array([0.0, np.pi / 2, np.pi / 2])
    assert fp().sweep_free(clearance, path, yaws, height=0.6)


# --------------------------------------------------------------------------- #
# clearance_above from the occupancy grid
# --------------------------------------------------------------------------- #


def make_occ() -> OccupancyGrid:
    return OccupancyGrid(
        resolution=0.10,
        origin_xyz=np.array([0.0, 0.0, 0.0]),
        dims=(20, 20, 20),
        params=LogOddsParams(),
    )


def test_clearance_above_bar():
    occ = make_occ()
    ground = np.zeros((20, 20), np.float32)
    ix, iy, iz_bar = 10, 10, 5  # z = 0.5 .. 0.6
    for _ in range(10):
        occ.update_hit((ix, iy, iz_bar))

    clearance = occ.clearance_above(ground)
    assert clearance[ix, iy] == pytest.approx(0.5, abs=1e-5)


def test_clearance_above_without_obstruction_is_capped():
    occ = make_occ()
    ground = np.zeros((20, 20), np.float32)
    clearance = occ.clearance_above(ground, max_height=1.5)
    assert clearance[10, 10] == pytest.approx(1.5, abs=1e-5)


def test_clearance_nan_when_ground_unknown():
    occ = make_occ()
    ground = np.zeros((20, 20), np.float32)
    ground[3, 3] = np.nan
    clearance = occ.clearance_above(ground)
    assert np.isnan(clearance[3, 3])


def test_ground_grid_resample():
    elev = np.full((4, 4), 1.0, np.float32)
    out = ground_grid_from_elevation(
        elev,
        elev_origin_xy=np.array([0.0, 0.0]),
        elev_resolution=0.05,
        occ_dims_xy=(2, 2),
        occ_origin_xyz=np.zeros(3),
        occ_resolution=0.10,
    )
    assert out.shape == (2, 2)
    assert np.allclose(out, 1.0)
