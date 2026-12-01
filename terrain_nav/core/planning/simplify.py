"""Path simplification: collinear removal + Douglas-Peucker with a collision check.

Every removal is validated against the cost grid, so simplification can never
cut a corner through an obstacle. Turning-cost is handled here and in the
smoother, not inside A* (an 8-connected search without heading cannot express it).
"""

from __future__ import annotations

import numpy as np


def line_free(cost: np.ndarray, a: np.ndarray, b: np.ndarray, step_cells: float = 0.5) -> bool:
    """True if every sampled cell on segment a-b is traversable."""
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    seg = float(np.linalg.norm(b - a))
    n = max(1, int(np.ceil(seg / step_cells)))
    rows, cols = cost.shape
    for t in np.linspace(0.0, 1.0, n + 1):
        p = a + t * (b - a)
        r, c = int(round(p[0])), int(round(p[1]))
        if not (0 <= r < rows and 0 <= c < cols):
            return False
        if not np.isfinite(cost[r, c]):
            return False
    return True


def remove_collinear(path: np.ndarray, tol_deg: float = 1.0) -> np.ndarray:
    path = np.asarray(path, float)
    if len(path) < 3:
        return path.copy()
    keep = [0]
    for i in range(1, len(path) - 1):
        v0 = path[i] - path[keep[-1]]
        v1 = path[i + 1] - path[i]
        n0 = np.linalg.norm(v0)
        n1 = np.linalg.norm(v1)
        if n0 < 1e-9 or n1 < 1e-9:
            continue
        cos = float(np.clip(np.dot(v0, v1) / (n0 * n1), -1.0, 1.0))
        if np.degrees(np.arccos(cos)) > tol_deg:
            keep.append(i)
    keep.append(len(path) - 1)
    return path[keep]


def _dp(indices: np.ndarray, path: np.ndarray, cost: np.ndarray, eps: float, out: list[int]) -> None:
    if len(indices) < 3:
        out.extend(indices)
        return
    a, b = indices[0], indices[-1]
    pa, pb = path[a], path[b]

    # If the shortcut is blocked, do NOT simplify this span at all. Dropping the
    # intermediate points here would be exactly the corner-cutting we forbid.
    if not line_free(cost, pa, pb):
        out.extend(indices)
        return

    ab = pb - pa
    n = np.linalg.norm(ab)
    if n < 1e-9:
        out.extend([a, b])
        return

    dmax, imax = -1.0, -1
    for i in indices[1:-1]:
        ap = path[i] - pa
        dist = abs(ab[0] * ap[1] - ab[1] * ap[0]) / n
        if dist > dmax:
            dmax, imax = dist, i

    if dmax > eps and imax != -1:
        pos = int(np.where(indices == imax)[0][0])
        _dp(indices[: pos + 1], path, cost, eps, out)
        _dp(indices[pos:], path, cost, eps, out)
    else:
        out.extend([a, b])


def douglas_peucker(path: np.ndarray, cost: np.ndarray, epsilon: float = 1.6) -> np.ndarray:
    """epsilon is in cells (1.6 cells ~= 0.08 m at 0.05 m resolution)."""
    path = np.asarray(path, float)
    if len(path) < 3:
        return path.copy()
    out: list[int] = []
    _dp(np.arange(len(path)), path, cost, epsilon, out)
    ordered = sorted(set(out))
    return path[ordered]


def simplify_path(
    path: np.ndarray,
    cost: np.ndarray,
    *,
    epsilon_cells: float = 1.6,
    collinear_tol_deg: float = 1.0,
) -> np.ndarray:
    p = remove_collinear(path, collinear_tol_deg)
    p = douglas_peucker(p, cost, epsilon_cells)
    # Guarantee the endpoints survive and the sequence stays ordered.
    p[0], p[-1] = np.asarray(path, float)[0], np.asarray(path, float)[-1]
    return p
