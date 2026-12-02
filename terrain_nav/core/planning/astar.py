"""Weighted A* on a 2D cost grid, 8-connected.

Deliberate omissions (plan v3 §9.1):

* No turning cost. An 8-connected search without heading in the state cannot
  assign a consistent turn penalty; smoothing happens in post-processing.
* No suboptimality bound is claimed. The ``w * C*`` guarantee only holds for an
  admissible heuristic with consistent edge costs, and our cost field is neither.

Included: the diagonal corner rule. A diagonal move is only legal when BOTH
orthogonal neighbours are traversable, otherwise the path can slip between two
diagonally touching obstacles.
"""

from __future__ import annotations

import heapq
import time

import numpy as np

SQRT2 = float(np.sqrt(2.0))

# (dr, dc, cost multiplier)
NEIGHBOURS = [
    (-1, 0, 1.0),
    (1, 0, 1.0),
    (0, -1, 1.0),
    (0, 1, 1.0),
    (-1, -1, SQRT2),
    (-1, 1, SQRT2),
    (1, -1, SQRT2),
    (1, 1, SQRT2),
]


def _octile(dr: int, dc: int) -> float:
    dr, dc = abs(dr), abs(dc)
    return (dr + dc) + (SQRT2 - 2.0) * min(dr, dc)


def _record_diagnostics(
    diagnostics: dict[str, object] | None,
    *,
    outcome: str,
    expansions: int,
    started_at: float,
    weight: float,
    timeout_s: float,
) -> None:
    """Record an already-decided outcome; never run inside the search loop."""
    if diagnostics is not None:
        diagnostics.update(
            outcome=outcome,
            expansions=int(expansions),
            elapsed_ms=(time.perf_counter() - started_at) * 1000.0,
            weight=float(weight),
            timeout_s=float(timeout_s),
        )


def astar(
    cost: np.ndarray,
    start: tuple[int, int],
    goal: tuple[int, int],
    *,
    weight: float = 2.0,
    timeout_s: float = 0.03,
    max_expansions: int = 150_000,
    diagnostics: dict[str, object] | None = None,
) -> list[tuple[int, int]] | None:
    """Return a list of (row, col) from start to goal, or None.

    ``cost`` must be +inf on untraversable cells.
    """
    cost = np.asarray(cost, float)
    if cost.ndim != 2:
        raise ValueError("cost must be 2-D")
    rows, cols = cost.shape
    sr, sc = int(start[0]), int(start[1])
    gr, gc = int(goal[0]), int(goal[1])

    def inside(r: int, c: int) -> bool:
        return 0 <= r < rows and 0 <= c < cols

    t_endpoint = time.perf_counter() if diagnostics is not None else 0.0
    if not inside(sr, sc) or not inside(gr, gc):
        if diagnostics is not None:
            _record_diagnostics(
                diagnostics, outcome="out_of_bounds", expansions=0,
                started_at=t_endpoint, weight=weight, timeout_s=timeout_s,
            )
        return None
    if not np.isfinite(cost[sr, sc]) or not np.isfinite(cost[gr, gc]):
        if diagnostics is not None:
            _record_diagnostics(
                diagnostics, outcome="blocked_endpoint", expansions=0,
                started_at=t_endpoint, weight=weight, timeout_s=timeout_s,
            )
        return None
    if (sr, sc) == (gr, gc):
        if diagnostics is not None:
            _record_diagnostics(
                diagnostics, outcome="success", expansions=0,
                started_at=t_endpoint, weight=weight, timeout_s=timeout_s,
            )
        return [(sr, sc)]

    t0 = time.perf_counter()
    open_heap: list[tuple[float, int, int]] = [(weight * _octile(sr - gr, sc - gc), sr, sc)]
    g_score: dict[tuple[int, int], float] = {(sr, sc): 0.0}
    came_from: dict[tuple[int, int], tuple[int, int]] = {}
    expansions = 0

    while open_heap:
        _, r, c = heapq.heappop(open_heap)
        if (r, c) == (gr, gc):
            path = [(r, c)]
            while (r, c) in came_from:
                r, c = came_from[(r, c)]
                path.append((r, c))
            path.reverse()
            if diagnostics is not None:
                _record_diagnostics(
                    diagnostics, outcome="success", expansions=expansions,
                    started_at=t0, weight=weight, timeout_s=timeout_s,
                )
            return path

        expansions += 1
        if expansions > max_expansions:
            if diagnostics is not None:
                _record_diagnostics(
                    diagnostics, outcome="max_expansions", expansions=expansions,
                    started_at=t0, weight=weight, timeout_s=timeout_s,
                )
            return None
        if expansions % 512 == 0 and (time.perf_counter() - t0) > timeout_s:
            if diagnostics is not None:
                _record_diagnostics(
                    diagnostics, outcome="timeout", expansions=expansions,
                    started_at=t0, weight=weight, timeout_s=timeout_s,
                )
            return None

        g_here = g_score[(r, c)]
        for dr, dc, mult in NEIGHBOURS:
            nr, nc = r + dr, c + dc
            if not inside(nr, nc):
                continue
            c_nb = cost[nr, nc]
            if not np.isfinite(c_nb):
                continue
            if dr != 0 and dc != 0:
                # Corner rule: both orthogonal neighbours must be traversable.
                if not np.isfinite(cost[r + dr, c]) or not np.isfinite(cost[r, c + dc]):
                    continue
            step = 0.5 * (cost[r, c] + c_nb) * mult
            tentative = g_here + step
            key = (nr, nc)
            if tentative < g_score.get(key, np.inf):
                g_score[key] = tentative
                came_from[key] = (r, c)
                f = tentative + weight * _octile(nr - gr, nc - gc)
                heapq.heappush(open_heap, (f, nr, nc))
    if diagnostics is not None:
        _record_diagnostics(
            diagnostics, outcome="no_path", expansions=expansions,
            started_at=t0, weight=weight, timeout_s=timeout_s,
        )
    return None
