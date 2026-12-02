"""Unit tests for the replanner triggers."""

from __future__ import annotations

import numpy as np
import pytest

from terrain_nav.core.planning.replanner import ReplanConfig, Replanner
from terrain_nav.core.types import PathPlan

INF = np.inf


def free_cost(n: int = 60) -> np.ndarray:
    return np.ones((n, n), float)


def a_plan(map_version: int = 0, status: str = "ok", stamp_ns: int = 0) -> PathPlan:
    return PathPlan(
        stamp_ns=stamp_ns, plan_id=1, map_version=map_version, status=status,
        waypoints=np.zeros((5, 3)), speed_limits=np.ones(5),
    )


def straight_rc(n: int = 20) -> np.ndarray:
    return np.column_stack([np.arange(n) + 20, np.full(n, 20)])


def test_no_plan_requires_replan():
    r = Replanner()
    assert r.should_replan(0, None, free_cost(), 0, None).needed


def test_fresh_valid_plan_does_not_replan():
    r = Replanner()
    p = a_plan(stamp_ns=1_000_000_000)
    r.note_plan(p)
    d = r.should_replan(1_100_000_000, p, free_cost(), 0, straight_rc())
    assert not d.needed


def test_map_version_change_is_rate_limited_while_path_is_clear():
    r = Replanner()
    p = a_plan(map_version=0, stamp_ns=1_000_000_000)
    r.note_plan(p)
    rc = straight_rc()
    d = r.should_replan(
        1_020_000_000, p, free_cost(), 7, rc, current_rc=rc[8]
    )
    assert not d.needed


def test_map_version_change_refreshes_at_control_cadence():
    r = Replanner()
    p = a_plan(map_version=0, stamp_ns=1_000_000_000)
    r.note_plan(p)
    rc = straight_rc()
    d = r.should_replan(
        1_060_000_000, p, free_cost(), 7, rc, current_rc=rc[8]
    )
    assert d.needed and d.reason == "map update" and d.keep_current


def test_map_version_change_without_robot_cell_is_conservative():
    r = Replanner()
    p = a_plan(map_version=0, stamp_ns=1_000_000_000)
    r.note_plan(p)
    d = r.should_replan(1_100_000_000, p, free_cost(), 7, straight_rc())
    assert d.needed and "map version" in d.reason


def test_periodic_replan():
    r = Replanner(ReplanConfig(period_s=0.5))
    p = a_plan(stamp_ns=0)
    r.note_plan(p)
    d = r.should_replan(750_000_000, p, free_cost(), 0, straight_rc())
    assert d.needed and d.reason == "periodic" and d.keep_current


def test_blocked_cell_ahead_forces_replan():
    r = Replanner()
    p = a_plan(stamp_ns=1_000_000_000)
    r.note_plan(p)
    cost = free_cost()
    rc = straight_rc()
    cost[rc[5, 0], rc[5, 1]] = INF
    d = r.should_replan(1_100_000_000, p, cost, 0, rc)
    assert d.needed and "blocked" in d.reason


def test_blocked_cell_beyond_lookahead_is_ignored():
    r = Replanner(ReplanConfig(lookahead_cells=5))
    p = a_plan(stamp_ns=1_000_000_000)
    r.note_plan(p)
    cost = free_cost()
    rc = straight_rc()
    cost[rc[10, 0], rc[10, 1]] = INF
    d = r.should_replan(1_100_000_000, p, cost, 0, rc)
    assert not d.needed


def test_block_check_lookahead_starts_at_robot_position():
    r = Replanner(ReplanConfig(lookahead_cells=5))
    p = a_plan(map_version=0, stamp_ns=1_000_000_000)
    r.note_plan(p)
    cost = free_cost()
    rc = straight_rc()
    cost[rc[12, 0], rc[12, 1]] = INF
    d = r.should_replan(
        1_100_000_000, p, cost, 1, rc, current_rc=rc[10]
    )
    assert d.needed and d.reason == "path blocked ahead"


def test_blocked_path_behind_robot_is_ignored():
    r = Replanner(ReplanConfig(lookahead_cells=5))
    p = a_plan(map_version=0, stamp_ns=1_000_000_000)
    r.note_plan(p)
    cost = free_cost()
    rc = straight_rc()
    cost[rc[2, 0], rc[2, 1]] = INF
    d = r.should_replan(
        1_100_000_000, p, cost, 1, rc, current_rc=rc[10]
    )
    assert d.reason == "map update" and d.keep_current


def test_cross_track_forces_replan():
    r = Replanner()
    p = a_plan(stamp_ns=1_000_000_000)
    r.note_plan(p)
    d = r.should_replan(1_100_000_000, p, free_cost(), 0, straight_rc(), cross_track_m=0.6)
    assert d.needed and "cross-track" in d.reason


def test_infeasible_status_forces_replan():
    r = Replanner()
    p = a_plan(status="infeasible", stamp_ns=1_000_000_000)
    r.note_plan(p)
    d = r.should_replan(1_100_000_000, p, free_cost(), 0, straight_rc())
    assert d.needed and "infeasible" in d.reason


def test_partial_status_does_not_force_replan():
    """A partial plan is normal: the goal simply lies beyond the observed window."""
    r = Replanner()
    p = a_plan(status="partial", stamp_ns=1_000_000_000)
    r.note_plan(p)
    d = r.should_replan(1_100_000_000, p, free_cost(), 0, straight_rc())
    assert not d.needed
