"""Integration test: flat floor -> plan -> navigation command."""

from __future__ import annotations

import numpy as np
import pytest

from terrain_nav.core.pipeline import NavigationPipeline, PipelineConfig
from terrain_nav.core.planning.footprint import FootprintSpec
from terrain_nav.core.safety.state_machine import State


def floor_points(xlim=(-2.0, 4.0), ylim=(-2.0, 2.0), step=0.10, z=0.0) -> np.ndarray:
    xs = np.arange(xlim[0], xlim[1], step)
    ys = np.arange(ylim[0], ylim[1], step)
    X, Y = np.meshgrid(xs, ys)
    return np.column_stack([X.ravel(), Y.ravel(), np.full(X.size, z)])


CFG = PipelineConfig(
    elev_origin=np.array([-3.0, -3.0]),
    elev_dims=(200, 200),
    occ_origin=np.array([-4.0, -4.0, 0.0]),
    occ_dims=(160, 160, 20),
)


def make_pipeline() -> NavigationPipeline:
    return NavigationPipeline(
        goal_xy=np.array([2.0, 0.0]),
        cfg=CFG,
        footprint_spec=FootprintSpec(length=0.75, width=0.40, margin=0.05, cell_size=0.10),
    )


def run_ticks(pipe: NavigationPipeline, points: np.ndarray, steps: int, pose=None):
    pose = np.array([0.0, 0.0, 0.0]) if pose is None else pose
    out = None
    for i in range(steps):
        out = pipe.tick(
            now_ns=i * 100_000_000,
            pose_xyyaw=pose,
            points_world=points,
            pose_confidence=1.0,
            sensor_age_s=0.0,
            dt=0.1,
        )
    return out


def test_pipeline_reaches_navigate_and_emits_forward_command():
    pipe = make_pipeline()
    out = run_ticks(pipe, floor_points(), steps=8)
    assert out is not None
    assert pipe.fsm.state is State.NAVIGATE
    assert out.command is not None, out.reason
    assert out.command.vx > 0.2
    assert abs(out.command.wz) < 0.3


def test_pipeline_without_points_never_navigates():
    pipe = make_pipeline()
    empty = np.zeros((0, 3))
    out = run_ticks(pipe, empty, steps=10)
    assert out is not None
    # Without observations the robot may creep into EXPLORATION, but it must
    # never drive at navigation speed.
    assert pipe.fsm.state is not State.NAVIGATE
    if out.command is not None:
        assert out.command.vx <= 0.35


def test_pipeline_never_plans_into_unknown():
    """A goal outside the observed window is approached via known-free cells only.

    The guarantee is not "no plan" -- the planner deliberately aims at the
    nearest known-free cell towards the goal. The guarantee is that no waypoint
    ever lands on an unknown cell.
    """
    pipe = NavigationPipeline(goal_xy=np.array([30.0, 30.0]), cfg=CFG)
    out = run_ticks(pipe, floor_points(), steps=8)
    assert out is not None
    if out.plan is not None:
        cost = pipe._apply_clearance_to_cost(pipe.trav.compute(pipe.elev, 7 * 100_000_000).cost)
        rc = pipe._world_to_elev_rc(out.plan.waypoints[:, :2])
        rows, cols = cost.shape
        for r, c in rc:
            assert 0 <= r < rows and 0 <= c < cols
            assert np.isfinite(cost[r, c]), "a waypoint landed on an unknown cell"


def test_map_version_changes_when_lethal_changes():
    pipe = make_pipeline()
    run_ticks(pipe, floor_points(), steps=6)
    v0 = pipe.elev.map_version

    # A SOLID wall (ground to 0.8 m), not a floating sheet: a 0.6 m robot would
    # legitimately pass under a floating sheet, so it must not be used to test
    # that blocking works.
    sheet = floor_points(xlim=(0.6, 0.7), ylim=(-1.0, 1.0), step=0.10)
    layers = [sheet.copy() for _ in range(16)]
    for i, layer in enumerate(layers):
        layer[:, 2] = 0.05 + i * 0.05
    wall = np.vstack(layers)
    for i in range(3):
        pipe.tick(
            now_ns=(10 + i) * 100_000_000,
            pose_xyyaw=np.array([0.0, 0.0, 0.0]),
            points_world=wall,
            dt=0.1,
        )
    assert pipe.elev.map_version > v0
