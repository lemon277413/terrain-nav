"""Corner rounding with collision validation.

Laplacian smoothing reduces curvature by moving points, which can push the path
into an obstacle and gives no control over deviation. A quadratic Bezier around
each corner has a bounded deviation (it never leaves the triangle) and can be
validated sample by sample.

If a rounded segment fails validation we halve the radius and try again; after
``max_tries`` we keep the sharp corner. A sharp corner is always safe.
"""

from __future__ import annotations

from typing import Callable

import numpy as np

Validator = Callable[[np.ndarray], bool]


def bezier_corner(
    path: np.ndarray,
    radius: float = 5.0,
    samples: int = 8,
    frozen: np.ndarray | None = None,
) -> np.ndarray:
    """Round interior corners with quadratic Beziers. Units are cells."""
    path = np.asarray(path, float)
    if len(path) < 3:
        return path.copy()
    frozen = np.zeros(len(path), bool) if frozen is None else np.asarray(frozen, bool)

    out = [path[0]]
    for i in range(1, len(path) - 1):
        prev_p, p, next_p = path[i - 1], path[i], path[i + 1]
        d_prev, d_next = p - prev_p, next_p - p
        l_prev, l_next = np.linalg.norm(d_prev), np.linalg.norm(d_next)

        if frozen[i] or l_prev < 1e-9 or l_next < 1e-9:
            out.append(p)
            continue

        r = min(radius, 0.4 * min(l_prev, l_next))
        a = p - d_prev / l_prev * r
        b = p + d_next / l_next * r
        out.append(a)
        for t in np.linspace(0.0, 1.0, samples + 2)[1:-1]:
            out.append((1 - t) ** 2 * a + 2 * (1 - t) * t * p + t**2 * b)
        out.append(b)
    out.append(path[-1])
    return np.asarray(out, float)


def smooth_path(
    path: np.ndarray,
    validator: Validator,
    *,
    radius: float = 5.0,
    samples: int = 8,
    frozen: np.ndarray | None = None,
    max_tries: int = 3,
) -> np.ndarray:
    """Round corners only where the result still validates under the footprint."""
    path = np.asarray(path, float)
    if len(path) < 3:
        return path.copy()
    r = radius
    for _ in range(max_tries):
        candidate = bezier_corner(path, radius=r, samples=samples, frozen=frozen)
        if validator(candidate):
            return candidate
        r *= 0.5
    return path.copy()
