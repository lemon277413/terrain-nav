"""Unit tests for free-run measurement and pure-pursuit following."""

from __future__ import annotations

import numpy as np
import pytest

from terrain_nav.core.control.path_follower import (
    FollowerConfig,
    PathFollower,
    free_run_ahead,
)
from terrain_nav.core.types import PathPlan

ORIGIN = np.array([-2.5, -2.5])
RES = 0.05
DIMS = (100, 100)  # 5 m x 5 m


def free_grid() -> np.ndarray:
    return np.ones(DIMS, bool)


def plan(path: np.ndarray, speeds=None, plan_id: int = 1) -> PathPlan:
    p = np.asarray(path, float)
    if p.shape[1] == 2:
        p = np.column_stack([p, np.zeros(len(p))])
    speeds = np.full(len(p), 1.0) if speeds is None else np.asarray(speeds, float)
    return PathPlan(
        stamp_ns=0, plan_id=plan_id, map_version=0,
        waypoints=p, speed_limits=speeds,
        curvature=np.zeros(len(p)), posture=np.zeros(len(p), np.int8),
    )


# --------------------------------------------------------------------------- #
# free_run_ahead
# --------------------------------------------------------------------------- #


def test_free_run_all_free_reaches_max():
    f = free_grid()
    d = free_run_ahead(f, ORIGIN, RES, np.array([0.0, 0.0]), 0.0, max_distance=2.0, step=0.05)
    assert d == pytest.approx(2.0)


def test_free_run_stops_at_unknown():
    f = free_grid()
    # Block a wall 0.5 m ahead along +x. Rows are x, columns are y.
    r = int(np.floor((0.5 - ORIGIN[0]) / RES))
    f[r, :] = False
    d = free_run_ahead(f, ORIGIN, RES, np.array([0.0, 0.0]), 0.0, max_distance=2.0, step=0.05)
    assert d == pytest.approx(0.50, abs=0.06)


def test_free_run_off_grid_is_zero():
    f = free_grid()
    d = free_run_ahead(f, ORIGIN, RES, np.array([100.0, 100.0]), 0.0)
    assert d == 0.0


# --------------------------------------------------------------------------- #
# follower
# --------------------------------------------------------------------------- #


def test_straight_path_drives_forward():
    fol = PathFollower()
    res, cmd = fol.compute(plan([[0, 0], [3, 0]]), np.array([0.0, 0.0, 0.0]), free_grid(), ORIGIN, RES)
    assert cmd is not None
    assert res.vx > 0.5
    assert abs(res.wz) < 1e-3


def test_offset_to_the_left_steers_right():
    fol = PathFollower()
    res, cmd = fol.compute(plan([[0, 0], [3, 0]]), np.array([0.0, 0.2, 0.0]), free_grid(), ORIGIN, RES)
    assert cmd is not None
    assert res.wz < 0, "path is to the robot's right, so it must steer right"


def test_offset_to_the_right_steers_left():
    fol = PathFollower()
    res, cmd = fol.compute(plan([[0, 0], [3, 0]]), np.array([0.0, -0.2, 0.0]), free_grid(), ORIGIN, RES)
    assert cmd is not None
    assert res.wz > 0


def test_large_cross_track_aborts():
    fol = PathFollower()
    res, cmd = fol.compute(plan([[0, 0], [3, 0]]), np.array([1.0, 0.9, 0.0]), free_grid(), ORIGIN, RES)
    assert cmd is None
    assert res.abort


def test_near_goal_reports_reached():
    fol = PathFollower(FollowerConfig(goal_tolerance=0.25))
    res, cmd = fol.compute(plan([[0, 0], [1, 0]]), np.array([0.9, 0.0, 0.0]), free_grid(), ORIGIN, RES)
    assert cmd is None
    assert res.reached_goal


def test_short_free_run_stops_the_robot():
    f = free_grid()
    r = int(np.floor((0.1 - ORIGIN[0]) / RES))
    f[r, :] = False
    fol = PathFollower()
    res, cmd = fol.compute(plan([[0, 0], [3, 0]]), np.array([0.0, 0.0, 0.0]), f, ORIGIN, RES)
    assert cmd is None, "no command may be issued when the braking distance does not fit"
    assert "free run" in res.reason


def test_plan_speed_limit_is_respected():
    fol = PathFollower()
    res, cmd = fol.compute(
        plan([[0, 0], [3, 0]], speeds=[0.3, 0.3]), np.array([0.0, 0.0, 0.0]), free_grid(), ORIGIN, RES
    )
    assert cmd is not None
    assert res.vx == pytest.approx(0.3, abs=1e-6)


def test_plan_ids_are_propagated_into_the_command():
    fol = PathFollower()
    _, cmd = fol.compute(plan([[0, 0], [3, 0]], plan_id=7), np.array([0.0, 0.0, 0.0]), free_grid(), ORIGIN, RES,
                         command_id=99)
    assert cmd is not None
    assert cmd.plan_id == 7 and cmd.command_id == 99


def test_target_behind_rotates_in_place():
    fol = PathFollower()
    res, cmd = fol.compute(plan([[0, 0], [3, 0]]), np.array([0.0, 0.0, np.pi]), free_grid(), ORIGIN, RES)
    assert cmd is not None
    assert res.vx == 0.0
    assert abs(res.wz) > 0
