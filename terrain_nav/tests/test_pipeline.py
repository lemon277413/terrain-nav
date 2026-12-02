"""Integration test: flat floor -> plan -> navigation command."""

from __future__ import annotations

import numpy as np
import pytest

from terrain_nav.core.pipeline import NavigationPipeline, PipelineConfig
from terrain_nav.core.planning.footprint import FootprintSpec
from terrain_nav.core.planning.replanner import ReplanDecision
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


def test_failed_safe_refresh_keeps_current_plan(monkeypatch):
    pipe = make_pipeline()
    points = floor_points()
    run_ticks(pipe, points, steps=8)
    current = pipe._plan
    assert current is not None

    monkeypatch.setattr(
        pipe.replanner,
        "should_replan",
        lambda *args, **kwargs: ReplanDecision(True, "map update", keep_current=True),
    )
    monkeypatch.setattr(pipe, "_make_plan", lambda *args, **kwargs: None)
    out = pipe.tick(
        now_ns=800_000_000,
        pose_xyyaw=np.array([0.0, 0.0, 0.0]),
        points_world=points,
        dt=0.1,
    )

    assert pipe._plan is current
    assert out.command is not None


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


def test_seed_reaches_seed_length_not_only_seed_radius():
    """The blind strip in front of the camera must be seeded out to seed_length.

    Regression: the slice that bounds the seeded region was sized by
    seed_radius alone, so the configured seed_length never applied and the
    unobserved band disconnected the start from the observed floor.
    """
    pipe = make_pipeline()
    pipe._seed_under_robot(np.array([0.0, 0.0, 0.0]), 0.0, now_ns=0)
    res = pipe.elev.params.resolution
    min_hits = pipe.elev.params.min_hits

    def hits_at(x: float, y: float) -> int:
        r, c = pipe.elev.world_to_cell(np.array([[x, y]]))[0]
        return int(pipe.elev.hits[r, c])

    for x in (0.65, 0.75, 0.85):
        assert hits_at(x, 0.0) >= min_hits, f"blind-strip cell x={x} was not seeded"
    assert hits_at(pipe.cfg.seed_length + 0.15, 0.0) == 0, "seed must stop at seed_length"


def test_plan_retargets_within_reachable_component():
    """An unknown goal is retargeted to a cell the robot can actually reach.

    Regression: the nearest finite cell in the whole grid may sit on an island
    across a blocked band, which makes A* fail and the robot freeze.
    """
    pipe = make_pipeline()
    rows, cols = pipe.elev.dims
    res = pipe.elev.params.resolution
    cost = np.full((rows, cols), np.inf, np.float32)
    rr, cc = np.mgrid[0:rows, 0:cols]

    start = pipe._world_to_elev_rc(np.array([0.0, 0.0]))[0]
    cost[(rr - start[0]) ** 2 + (cc - start[1]) ** 2 <= (0.40 / res) ** 2] = 1.0

    # An isolated free island right next to the goal, unreachable from start.
    goal = pipe._world_to_elev_rc(np.array([2.0, 0.0]))[0]
    cost[(rr - goal[0]) ** 2 + (cc - goal[1]) ** 2 <= (0.05 / res) ** 2] = 1.0

    plan = pipe._make_plan(0, np.array([0.0, 0.0]), cost)
    assert plan is not None, "retargeting produced no plan at all"
    d = np.linalg.norm(plan.waypoints[:, :2], axis=1)
    assert float(d.max()) <= 0.45, "the plan reached for the unreachable island"


def _disc_cost(pipe: NavigationPipeline, radius_m: float = 0.40) -> np.ndarray:
    rows, cols = pipe.elev.dims
    res = pipe.elev.params.resolution
    cost = np.full((rows, cols), np.inf, np.float32)
    rr, cc = np.mgrid[0:rows, 0:cols]
    start = pipe._world_to_elev_rc(np.array([0.0, 0.0]))[0]
    cost[(rr - start[0]) ** 2 + (cc - start[1]) ** 2 <= (radius_m / res) ** 2] = 1.0
    return cost


def test_plan_retargets_when_goal_is_finite_but_disconnected():
    """A finite goal on another island is as unreachable as an unknown one.

    Regression: gating the retarget on `finite(goal)` only sent this case to the
    shortened fallback while still reporting status="ok".
    """
    pipe = make_pipeline()
    cost = _disc_cost(pipe)
    rows, cols = cost.shape
    res = pipe.elev.params.resolution
    rr, cc = np.mgrid[0:rows, 0:cols]
    goal = pipe._world_to_elev_rc(np.array([2.0, 0.0]))[0]
    cost[(rr - goal[0]) ** 2 + (cc - goal[1]) ** 2 <= (0.05 / res) ** 2] = 1.0
    assert np.isfinite(cost[goal[0], goal[1]]), "precondition: the goal itself is free"

    plan = pipe._make_plan(0, np.array([0.0, 0.0]), cost)
    assert plan is not None
    assert plan.status == "partial", "a retargeted plan must not claim to reach the goal"
    assert float(np.linalg.norm(plan.waypoints[:, :2], axis=1).max()) <= 0.45


def _corridor_cost(pipe: NavigationPipeline, x0: float, x1: float, half_width: float) -> np.ndarray:
    rows, cols = pipe.elev.dims
    res = pipe.elev.params.resolution
    cost = np.full((rows, cols), np.inf, np.float32)
    rr, cc = np.mgrid[0:rows, 0:cols]
    x = pipe.elev.origin[0] + (rr + 0.5) * res
    y = pipe.elev.origin[1] + (cc + 0.5) * res
    cost[(x >= x0) & (x <= x1) & (np.abs(y) <= half_width)] = 1.0
    return cost


def test_plan_makes_progress_when_goal_is_behind_unknown():
    """A goal behind the reachable region must not degenerate to a one-cell plan."""
    pipe = NavigationPipeline(goal_xy=np.array([-2.0, 0.0]), cfg=CFG)
    cost = _corridor_cost(pipe, 0.0, 0.60, 0.15)
    plan = pipe._make_plan(0, np.array([0.0, 0.0]), cost)
    assert plan is not None, "no plan although the corridor ahead is free"
    assert plan.status == "partial"
    start_rc = pipe._world_to_elev_rc(np.array([0.0, 0.0]))[0]
    last_rc = pipe._world_to_elev_rc(plan.waypoints[-1:, :2])[0]
    assert np.hypot(*(last_rc - start_rc)) >= 2.0, "the plan must leave the start cell"


def test_plan_ignores_disconnected_finite_island_behind():
    """The unknown goal is behind; a finite island also lies behind but elsewhere.

    Guards against retargeting to the globally nearest finite cell instead of a
    reachable one.
    """
    pipe = NavigationPipeline(goal_xy=np.array([-2.0, 0.0]), cfg=CFG)
    cost = _corridor_cost(pipe, 0.0, 0.60, 0.15)
    rows, cols = cost.shape
    res = pipe.elev.params.resolution
    rr, cc = np.mgrid[0:rows, 0:cols]
    island = pipe._world_to_elev_rc(np.array([-0.5, 0.0]))[0]
    cost[(rr - island[0]) ** 2 + (cc - island[1]) ** 2 <= (0.05 / res) ** 2] = 1.0
    assert np.isfinite(cost[island[0], island[1]]), "precondition: the goal island is free"

    plan = pipe._make_plan(0, np.array([0.0, 0.0]), cost)
    assert plan is not None
    assert plan.status == "partial"
    start_rc = pipe._world_to_elev_rc(np.array([0.0, 0.0]))[0]
    last_rc = pipe._world_to_elev_rc(plan.waypoints[-1:, :2])[0]
    assert np.hypot(*(last_rc - start_rc)) >= 2.0, "the plan must leave the start cell"


def test_plan_marks_partial_when_full_search_times_out(monkeypatch):
    """When A* exhausts its budget, the shortened plan must be marked partial."""
    import terrain_nav.core.pipeline as pl

    real = pl.astar
    calls = {"n": 0}
    weights: list[float] = []

    def first_none(cost, start, goal, **kw):
        calls["n"] += 1
        weights.append(kw.get("weight"))
        return None if calls["n"] == 1 else real(cost, start, goal, **kw)

    monkeypatch.setattr(pl, "astar", first_none)
    pipe = make_pipeline()
    plan = pipe._make_plan(0, np.array([0.0, 0.0]), _disc_cost(pipe))
    assert calls["n"] >= 2, "the reduced-horizon fallback was not exercised"
    assert plan is not None
    assert plan.status == "partial"
    assert all(w == pl.PLAN_WEIGHT for w in weights), "the fallback must use PLAN_WEIGHT too"


def test_make_plan_passes_plan_weight(monkeypatch):
    import terrain_nav.core.pipeline as pl

    seen: list[float] = []
    real = pl.astar

    def spy(cost, start, goal, **kw):
        seen.append(kw.get("weight"))
        return real(cost, start, goal, **kw)

    monkeypatch.setattr(pl, "astar", spy)
    pipe = make_pipeline()
    assert pipe._make_plan(0, np.array([0.0, 0.0]), _disc_cost(pipe)) is not None
    assert seen and all(w == pl.PLAN_WEIGHT for w in seen)


def test_diagnostic_sink_does_not_issue_extra_astar_queries(monkeypatch):
    """Passive diagnostics may observe full + fallback searches, not add probes."""
    import terrain_nav.core.pipeline as pl

    calls = 0

    def always_timeout(cost, start, goal, **kw):
        nonlocal calls
        calls += 1
        stats = kw.get("diagnostics")
        if stats is not None:
            stats.update(outcome="timeout", expansions=512, elapsed_ms=31.0)
        return None

    monkeypatch.setattr(pl, "astar", always_timeout)
    events: list[dict[str, object]] = []
    pipe = NavigationPipeline(
        goal_xy=np.array([2.0, 0.0]),
        cfg=CFG,
        diagnostic_sink=events.append,
    )

    assert pipe._make_plan(0, np.array([0.0, 0.0]), _disc_cost(pipe)) is None
    assert calls == 2, "diagnostics must not repeat full/fallback searches"
    plan_events = [event for event in events if event["event"] == "plan"]
    assert len(plan_events) == 1
    assert plan_events[0]["outcome"] == "fail"
    assert plan_events[0]["reason"] == "astar_failed"


def test_support_keeps_start_plannable_while_stationary():
    """A robot standing still must not lose the ability to plan.

    Regression: support cells expire after fresh_max_s because only cells with
    hits < min_hits are re-seeded; cost[start] then becomes inf and no plan can
    ever be produced again.
    """
    pipe = make_pipeline()
    pose = np.array([0.0, 0.0, 0.0])
    run_ticks(pipe, floor_points(), steps=6)  # observe the floor once

    empty = np.zeros((0, 3))
    out = None
    for i in range(80):  # 8 s of standing still, > fresh_max_s (5 s)
        out = pipe.tick(
            now_ns=(10 + i) * 100_000_000, pose_xyyaw=pose, points_world=empty, dt=0.1
        )

    # The guarantee is a COMMAND, not merely a plan: the follower must see the
    # same feasibility mask the planner used.
    assert out is not None
    assert out.command is not None, f"stationary robot got no command: {out.reason!r}"
    assert out.command.vx > 0.2

    # The replanner must judge the path on the same cost the planner used; a
    # support-only waypoint is inf in the map-only cost.
    now = 95 * 100_000_000
    res = pipe.trav.compute(pipe.elev, now)
    map_cost, blocked = pipe._apply_clearance_to_cost(res.cost, return_blocked=True)
    cost, _ = pipe._apply_support(map_cost, res.lethal, blocked, pose)
    decision = pipe.replanner.should_replan(
        now, pipe._plan, cost, pipe.elev.map_version, pipe._plan_rc
    )
    assert decision.reason != "path blocked ahead", decision.reason


def test_support_does_not_open_distant_unknown():
    pipe = make_pipeline()
    cost = np.full(pipe.elev.dims, np.inf, np.float32)
    lethal = np.zeros(pipe.elev.dims, bool)
    no_clr = np.zeros(pipe.elev.dims, bool)
    out, free = pipe._apply_support(cost, lethal, no_clr, np.zeros(3))
    start_rc = pipe._world_to_elev_rc(np.zeros(2))[0]
    far_rc = pipe._world_to_elev_rc(np.array([2.0, 0.0]))[0]
    assert np.isfinite(out[start_rc[0], start_rc[1]]) and free[start_rc[0], start_rc[1]]
    assert not np.isfinite(out[far_rc[0], far_rc[1]]), "support must stay local"
    assert not free[far_rc[0], far_rc[1]]


def test_support_does_not_clear_lethal():
    pipe = make_pipeline()
    cost = np.full(pipe.elev.dims, np.inf, np.float32)
    lethal = np.zeros(pipe.elev.dims, bool)
    no_clr = np.zeros(pipe.elev.dims, bool)
    r, c = pipe._world_to_elev_rc(np.zeros(2))[0]
    lethal[r, c] = True
    out, free = pipe._apply_support(cost, lethal, no_clr, np.zeros(3))
    assert not np.isfinite(out[r, c]), "a lethal cell must stay closed"
    assert not free[r, c]


def test_support_does_not_reopen_clearance_blocked_cell():
    """A wall/bar blocked by the 3D clearance check is not 2D-lethal, but the
    support domain must never re-open it."""
    pipe = make_pipeline()
    cost = np.full(pipe.elev.dims, np.inf, np.float32)
    lethal = np.zeros(pipe.elev.dims, bool)
    clearance_blocked = np.zeros(pipe.elev.dims, bool)
    r, c = pipe._world_to_elev_rc(np.zeros(2))[0]
    clearance_blocked[r, c] = True
    out, free = pipe._apply_support(cost, lethal, clearance_blocked, np.zeros(3))
    assert not np.isfinite(out[r, c]), "clearance must win over support"
    assert not free[r, c]


def test_map_version_not_bumped_by_pose_only_support_shift():
    """The support domain moves with the pose; map_version must track the map."""
    pipe = make_pipeline()
    run_ticks(pipe, floor_points(), steps=6)
    v0 = pipe.elev.map_version
    empty = np.zeros((0, 3))
    for i in range(3):
        pipe.tick(
            now_ns=(10 + i) * 100_000_000,
            pose_xyyaw=np.array([0.2, 0.0, 0.0]),
            points_world=empty,
            dt=0.1,
        )
    assert pipe.elev.map_version == v0, "map_version must not depend on the support mask"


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
