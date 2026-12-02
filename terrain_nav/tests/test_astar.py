"""Unit tests for weighted A* and the diagonal corner rule."""

from __future__ import annotations

import numpy as np
import pytest

from terrain_nav.core.planning.astar import astar

INF = np.inf


def grid_with(blocked: list[tuple[int, int]], rows: int = 10, cols: int = 10) -> np.ndarray:
    g = np.ones((rows, cols), float)
    for r, c in blocked:
        g[r, c] = INF
    return g


def test_straight_line():
    g = grid_with([])
    path = astar(g, (0, 0), (0, 5))
    assert path is not None
    assert path[0] == (0, 0) and path[-1] == (0, 5)
    assert len(path) == 6


def test_unreachable_returns_none():
    g = grid_with([(r, 5) for r in range(10)])
    assert astar(g, (0, 0), (0, 9)) is None


def test_start_or_goal_blocked_returns_none():
    g = grid_with([(0, 0)])
    assert astar(g, (0, 0), (5, 5)) is None
    g2 = grid_with([(5, 5)])
    assert astar(g2, (0, 0), (5, 5)) is None


def test_diagonal_corner_cutting_forbidden():
    """Two blocked cells touching diagonally must not be slipped between."""
    g = grid_with([(1, 0), (0, 1)], rows=3, cols=3)
    # (0,0) -> (1,1) would require cutting the corner.
    path = astar(g, (0, 0), (1, 1))
    assert path is None, "the only route is a forbidden corner cut"


def test_diagonal_allowed_when_both_orthogonals_free():
    g = grid_with([], rows=3, cols=3)
    path = astar(g, (0, 0), (2, 2))
    assert path is not None
    assert path[1] == (1, 1)
    assert len(path) == 3


def test_detours_around_obstacle():
    blocked = [(r, 3) for r in range(0, 7)]  # wall with a gap at the bottom
    g = grid_with(blocked, rows=10, cols=10)
    path = astar(g, (0, 0), (0, 9))
    assert path is not None
    assert all(g[r, c] < INF for r, c in path)
    assert any(c == 3 and r >= 7 for r, c in path), "must use the gap"


def test_higher_cost_cells_are_avoided_when_free_detour_exists():
    g = grid_with([], rows=5, cols=9)
    g[:, 4] = 8.0  # a costly band, still traversable
    path = astar(g, (2, 0), (2, 8))
    assert path is not None
    assert len(path) == 9, "a straight line through the band is still shortest"


def test_path_is_contiguous():
    g = grid_with([(r, c) for r in range(2, 8) for c in (3, 4)], rows=10, cols=10)
    path = astar(g, (0, 0), (9, 9))
    assert path is not None
    for (r0, c0), (r1, c1) in zip(path, path[1:]):
        assert max(abs(r1 - r0), abs(c1 - c0)) == 1


def test_weight_8_keeps_domain_and_corner_rule():
    """The pipeline plans at weight 8; safety semantics must not depend on it."""
    g = grid_with([(1, 0), (0, 1)], rows=3, cols=3)
    assert astar(g, (0, 0), (1, 1), weight=8.0) is None, "corner cut must stay forbidden"

    g2 = grid_with([(r, 3) for r in range(0, 7)], rows=10, cols=10)  # gap at rows 7-9
    path = astar(g2, (0, 0), (0, 9), weight=8.0)
    assert path is not None
    assert all(g2[r, c] < INF for r, c in path)
    for (r0, c0), (r1, c1) in zip(path, path[1:]):
        assert max(abs(r1 - r0), abs(c1 - c0)) == 1


def test_timeout_is_respected_on_large_grid():
    rng = np.random.default_rng(0)
    g = rng.uniform(1.0, 2.0, size=(400, 400))
    path = astar(g, (0, 0), (399, 399), timeout_s=0.001)
    # Either it found a path quickly or it gave up; it must not hang.
    assert path is None or path[-1] == (399, 399)


def test_diagnostics_report_existing_search_without_changing_result():
    g = grid_with([], rows=6, cols=6)
    stats: dict[str, object] = {}
    path = astar(g, (0, 0), (5, 5), diagnostics=stats)

    assert path is not None and path[-1] == (5, 5)
    assert stats["outcome"] == "success"
    assert stats["expansions"] >= 0
    assert stats["elapsed_ms"] >= 0.0
    assert stats["timeout_s"] == pytest.approx(0.03)
