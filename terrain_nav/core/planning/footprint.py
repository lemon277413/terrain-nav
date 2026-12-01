"""Gridded footprint with pre-computed heading masks and swept-volume checks.

The circular distance field in the cost layer is SOFT guidance only. This module
is the sole authority on feasibility (plan v3 §9.3).

Why a gridded mask and not 16 perimeter samples: a sparse perimeter misses a
thin post that pokes up inside the body outline. A filled 5 cm mask cannot.

Why both a rectangle and a circular field: a circle large enough to contain the
0.75 m body (r = 0.38 m) makes a 0.90 m corridor impassable; a rectangle alone
lets A* clip inside corners. Soft circle for guidance, hard rectangle for truth.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class FootprintSpec:
    length: float = 0.75  # body x extent incl. legs, ASSUMPTION pending measurement
    width: float = 0.40  # body y extent incl. legs, ASSUMPTION pending measurement
    margin: float = 0.05  # dynamic envelope allowance, ASSUMPTION
    cell_size: float = 0.10  # must match the occupancy grid resolution
    n_headings: int = 72  # 5 degree resolution

    def __post_init__(self) -> None:
        if self.length <= 0 or self.width <= 0:
            raise ValueError("length and width must be positive")
        if self.n_headings < 4:
            raise ValueError("n_headings must be >= 4")


class Footprint:
    """Pre-computed rotated cell offsets for every heading."""

    def __init__(self, spec: FootprintSpec | None = None) -> None:
        self.spec = spec or FootprintSpec()
        self._masks = self._precompute()

    def _precompute(self) -> list[np.ndarray]:
        s = self.spec
        half_l = 0.5 * (s.length + 2 * s.margin)
        half_w = 0.5 * (s.width + 2 * s.margin)
        cs = s.cell_size

        xs = np.arange(-half_l + cs / 2, half_l, cs)
        ys = np.arange(-half_w + cs / 2, half_w, cs)
        if len(xs) == 0 or len(ys) == 0:
            raise ValueError("footprint smaller than one cell")
        X, Y = np.meshgrid(xs, ys)
        pts = np.column_stack([X.ravel(), Y.ravel()])

        masks: list[np.ndarray] = []
        for h in range(s.n_headings):
            th = 2.0 * np.pi * h / s.n_headings
            c, sn = np.cos(th), np.sin(th)
            rx = pts[:, 0] * c - pts[:, 1] * sn
            ry = pts[:, 0] * sn + pts[:, 1] * c
            cells = np.round(np.column_stack([rx, ry]) / cs).astype(np.int64)
            cells = np.unique(cells, axis=0)
            masks.append(cells)
        return masks

    # -- heading ------------------------------------------------------------ #

    def heading_index(self, yaw: float) -> int:
        n = self.spec.n_headings
        return int(round((yaw % (2.0 * np.pi)) / (2.0 * np.pi) * n)) % n

    def cells(self, rc: tuple[int, int], yaw: float) -> np.ndarray:
        return self._masks[self.heading_index(yaw)] + np.asarray(rc, np.int64)

    def mask_size(self) -> int:
        return max(len(m) for m in self._masks)

    # -- checks ------------------------------------------------------------- #

    @staticmethod
    def _lookup(clearance: np.ndarray, cells: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        rows, cols = clearance.shape
        inside = (
            (cells[:, 0] >= 0) & (cells[:, 0] < rows) & (cells[:, 1] >= 0) & (cells[:, 1] < cols)
        )
        safe = np.where(inside[:, None], cells, 0)
        values = clearance[safe[:, 0], safe[:, 1]]
        # Out-of-bounds or unknown ground means "not known to be free".
        values = np.where(inside, values, np.nan)
        return values, inside

    def is_free(
        self,
        clearance: np.ndarray,
        rc: tuple[int, int],
        yaw: float,
        height: float,
    ) -> bool:
        """True only if every footprint cell has at least ``height`` of free space."""
        cells = self.cells(rc, yaw)
        values, _ = self._lookup(clearance, cells)
        if not np.all(np.isfinite(values)):
            return False
        return bool(np.min(values) >= height)

    def sweep_free(
        self,
        clearance: np.ndarray,
        path_rc: np.ndarray,
        yaws: np.ndarray,
        height: float,
        max_step_cells: float = 0.2,
    ) -> bool:
        """Check every pose along the path, interpolated so mid-segment is covered."""
        path_rc = np.atleast_2d(np.asarray(path_rc, float))
        yaws = np.atleast_1d(np.asarray(yaws, float))
        if len(path_rc) != len(yaws):
            raise ValueError("path_rc and yaws must have the same length")
        if len(path_rc) == 1:
            return self.is_free(clearance, tuple(map(int, path_rc[0])), float(yaws[0]), height)

        for i in range(len(path_rc) - 1):
            a, b = path_rc[i], path_rc[i + 1]
            seg = float(np.linalg.norm(b - a))
            n = max(1, int(np.ceil(seg / max_step_cells)))
            for t in np.linspace(0.0, 1.0, n + 1):
                p = a + t * (b - a)
                y = float(yaws[i] + t * (yaws[i + 1] - yaws[i]))
                if not self.is_free(clearance, (int(round(p[0])), int(round(p[1]))), y, height):
                    return False
        return True


def ground_grid_from_elevation(
    elevation_h: np.ndarray,
    elev_origin_xy: np.ndarray,
    elev_resolution: float,
    occ_dims_xy: tuple[int, int],
    occ_origin_xyz: np.ndarray,
    occ_resolution: float,
) -> np.ndarray:
    """Resample an elevation surface onto the occupancy grid's (X, Y) columns."""
    xi = occ_origin_xyz[0] + (np.arange(occ_dims_xy[0]) + 0.5) * occ_resolution
    yi = occ_origin_xyz[1] + (np.arange(occ_dims_xy[1]) + 0.5) * occ_resolution
    rr = np.floor((xi - elev_origin_xy[0]) / elev_resolution).astype(int)
    cc = np.floor((yi - elev_origin_xy[1]) / elev_resolution).astype(int)

    h, w = elevation_h.shape
    ok_r = (rr >= 0) & (rr < h)
    ok_c = (cc >= 0) & (cc < w)
    rr_c = np.clip(rr, 0, h - 1)
    cc_c = np.clip(cc, 0, w - 1)

    filled = fill_small_gaps(np.asarray(elevation_h, np.float32), max_gap_cells=2)
    out = np.asarray(filled[np.ix_(rr_c, cc_c)], np.float32).copy()
    out[~ok_r, :] = np.nan
    out[:, ~ok_c] = np.nan
    return out


def fill_small_gaps(grid: np.ndarray, max_gap_cells: int = 2) -> np.ndarray:
    """Nearest-neighbour fill of holes no wider than ``max_gap_cells``.

    Sparse sources (LiDAR, coarse depth) leave single-cell holes that make a
    later resample miss every other sample. Filling only tiny gaps keeps real
    unknown regions unknown while making the surface usable.
    """
    mask = np.isfinite(grid)
    if mask.all() or not mask.any():
        return grid
    from scipy.ndimage import distance_transform_edt

    dist, (ir, ic) = distance_transform_edt(~mask, return_indices=True)
    out = grid[ir, ic].astype(np.float32)
    out[dist > max_gap_cells] = np.nan
    return out
