"""Unit tests for path simplification and Bezier corner rounding."""

from __future__ import annotations

import numpy as np
import pytest

from terrain_nav.core.planning.simplify import (
    douglas_peucker,
    line_free,
    remove_collinear,
    simplify_path,
)
from terrain_nav.core.planning.smooth import bezier_corner, smooth_path

INF = np.inf


def free_grid(rows: int = 20, cols: int = 20) -> np.ndarray:
    return np.ones((rows, cols), float)


# --------------------------------------------------------------------------- #
# line_free
# --------------------------------------------------------------------------- #


def test_line_free_through_obstacle_is_false():
    g = free_grid()
    g[10, 10] = INF
    assert not line_free(g, np.array([10, 0]), np.array([10, 20]))


def test_line_free_on_open_grid_is_true():
    g = free_grid()
    assert line_free(g, np.array([2, 2]), np.array([2, 17]))


# --------------------------------------------------------------------------- #
# collinear
# --------------------------------------------------------------------------- #


def test_collinear_points_removed():
    p = np.array([[0, 0], [0, 1], [0, 2], [0, 3]], float)
    out = remove_collinear(p)
    assert out.shape == (2, 2)
    assert np.allclose(out[0], [0, 0]) and np.allclose(out[-1], [0, 3])


def test_corner_preserved():
    p = np.array([[0, 0], [0, 2], [2, 2]], float)
    out = remove_collinear(p)
    assert out.shape[0] == 3


# --------------------------------------------------------------------------- #
# Douglas-Peucker
# --------------------------------------------------------------------------- #


def test_dp_removes_points_on_straight_line():
    path = np.column_stack([np.zeros(11), np.arange(11)]).astype(float)
    g = free_grid()
    out = douglas_peucker(path, g, epsilon=1.0)
    assert out.shape[0] == 2


def test_dp_keeps_vertices_of_a_detour():
    path = np.array([[0, 0], [0, 3], [3, 3], [3, 6]], float)
    g = free_grid()
    out = douglas_peucker(path, g, epsilon=0.5)
    assert out.shape[0] >= 3


def test_dp_never_shortcuts_through_an_obstacle():
    """Regression: when the shortcut is blocked we must keep the detour, not drop
    the intermediate points."""
    g = free_grid()
    g[0:8, 4:6] = INF  # wall from the top, leaving a gap at row 8
    path = np.array([[0, 0], [8, 0], [8, 9], [0, 9]], float)

    assert not line_free(g, path[0], path[-1]), "premise: the shortcut is blocked"

    out = douglas_peucker(path, g, epsilon=10.0)  # huge epsilon: simplify greedily
    assert len(out) >= 4, "a blocked shortcut must prevent simplification"
    for a, b in zip(out, out[1:]):
        assert line_free(g, a, b), f"segment {a}->{b} crosses the wall"


def test_simplify_path_keeps_endpoints():
    path = np.array([[0, 0], [0, 1], [1, 2], [2, 3], [3, 3]], float)
    g = free_grid()
    out = simplify_path(path, g)
    assert np.allclose(out[0], path[0])
    assert np.allclose(out[-1], path[-1])


# --------------------------------------------------------------------------- #
# Bezier
# --------------------------------------------------------------------------- #


def test_straight_path_is_unchanged_by_bezier():
    path = np.array([[0, 0], [0, 5], [0, 10]], float)
    out = bezier_corner(path, radius=3.0, samples=4)
    # The middle vertex is collinear: the Bezier degenerates onto the line,
    # so the constant coordinate (index 0) must stay zero.
    assert np.allclose(out[:, 0], 0.0)


def test_corner_is_rounded():
    path = np.array([[0, 0], [0, 10], [10, 10]], float)
    out = bezier_corner(path, radius=3.0, samples=6)
    assert len(out) > 3
    # The original sharp corner must no longer be a vertex.
    assert not any(np.allclose(pt, [0, 10]) for pt in out)
    # And every point stays inside the triangle (no overshoot).
    assert np.all(out[:, 0] >= -1e-9) and np.all(out[:, 1] <= 10 + 1e-9)


def test_smooth_falls_back_to_sharp_when_validator_rejects():
    path = np.array([[0, 0], [0, 10], [10, 10]], float)
    out = smooth_path(path, validator=lambda p: False, radius=5.0)
    assert np.allclose(out, path)


def test_smooth_accepts_when_validator_passes():
    path = np.array([[0, 0], [0, 10], [10, 10]], float)
    out = smooth_path(path, validator=lambda p: True, radius=5.0)
    assert len(out) > 3


def test_frozen_vertex_is_not_smoothed():
    path = np.array([[0, 0], [0, 10], [10, 10]], float)
    frozen = np.array([False, True, False])
    out = bezier_corner(path, radius=5.0, frozen=frozen)
    assert any(np.allclose(pt, [0, 10]) for pt in out)
