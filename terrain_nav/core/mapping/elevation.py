"""2.5D elevation surface built by information-weighted fusion.

Separation of concerns (plan v3 §7):

* ``measurement_var`` -- how well the surface was measured. Updated ONLY by fusion.
* ``last_update_ns``  -- how recently it was observed. Updated ONLY by observation time.

They are never substituted for one another. Effective uncertainty is computed at
read time as ``var_meas + Q_DECAY * age_s``, so decay is driven by elapsed TIME,
not by frame count. This is the fix for the frame-rate-coupled decay bug.

Note on the Kalman update: with gain ``K = var/(var+var_meas)`` the posterior
variance is ``(1-K)*var``, NOT ``K*var``. v3 §7.1 of the plan has this typo;
this implementation is the correct one.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.ndimage import distance_transform_edt, median_filter, uniform_filter

NAN = np.nan


@dataclass(frozen=True)
class ElevationParams:
    resolution: float = 0.05
    q_decay: float = 1e-4  # m^2 / s, variance growth while unobserved
    var_max: float = 0.05  # m^2
    fresh_max_s: float = 5.0
    gate: float = 0.30  # m, temporal gating for surface fusion (> 0.16 m step)
    min_hits: int = 2
    var_min: float = 1e-4
    var_meas_max: float = 0.01
    # Sparse sources leave single-cell holes that make the 3x3 slope fit fail
    # everywhere. Cells within this many cells of a real measurement inherit it.
    max_gap_fill_cells: int = 2


class ElevationMap:
    """Local rolling elevation grid in world coordinates."""

    def __init__(
        self,
        origin_xy: np.ndarray,
        dims: tuple[int, int] = (160, 160),
        params: ElevationParams | None = None,
    ) -> None:
        self.params = params or ElevationParams()
        self.origin = np.asarray(origin_xy, float).copy()
        self.dims = (int(dims[0]), int(dims[1]))
        shape = self.dims
        self.h = np.full(shape, np.nan, np.float32)
        self.var = np.full(shape, np.nan, np.float32)
        self.last_update_ns = np.zeros(shape, np.int64)
        self.hits = np.zeros(shape, np.uint16)
        self._initialised = np.zeros(shape, bool)
        self.map_version = 0

    def bump_map_version(self) -> None:
        self.map_version += 1

    # -- indexing ----------------------------------------------------------- #

    def world_to_cell(self, xy: np.ndarray) -> np.ndarray:
        xy = np.atleast_2d(np.asarray(xy, float))
        rc = np.floor((xy - self.origin) / self.params.resolution).astype(np.int64)
        return rc  # (N, 2) as (row, col) == (x index, y index)

    def cell_to_world(self, rc: np.ndarray) -> np.ndarray:
        rc = np.atleast_2d(rc).astype(float)
        return self.origin + (rc + 0.5) * self.params.resolution

    def _in_bounds(self, rc: np.ndarray) -> np.ndarray:
        return (
            (rc[:, 0] >= 0)
            & (rc[:, 0] < self.dims[0])
            & (rc[:, 1] >= 0)
            & (rc[:, 1] < self.dims[1])
        )

    # -- fusion ------------------------------------------------------------- #

    def integrate_points(
        self,
        points_world: np.ndarray,
        now_ns: int,
        robot_ground_z: float = NAN,
    ) -> int:
        """Fuse a world-frame point cloud. Returns the number of updated cells."""
        pts = np.atleast_2d(np.asarray(points_world, float))
        if pts.size == 0:
            return 0
        pts = pts[np.all(np.isfinite(pts), axis=1)]
        if len(pts) == 0:
            return 0

        rc = self.world_to_cell(pts[:, :2])
        ok = self._in_bounds(rc)
        if not np.any(ok):
            return 0
        pts, rc = pts[ok], rc[ok]

        flat = rc[:, 0] * self.dims[1] + rc[:, 1]
        order = np.argsort(flat, kind="stable")
        flat_s = flat[order]
        z_s = pts[order, 2]
        uniq, starts = np.unique(flat_s, return_index=True)
        groups = np.split(z_s, starts[1:]) if len(starts) > 1 else [z_s]

        p = self.params
        updated = 0
        for f, zvals in zip(uniq, groups):
            r, c = divmod(int(f), self.dims[1])
            z_med = float(np.median(zvals))
            mad = float(np.median(np.abs(zvals - z_med)))
            var_meas = float(np.clip((1.4826 * mad) ** 2, p.var_min, p.var_meas_max))

            if not self._initialised[r, c]:
                h_pred = float(robot_ground_z)
            else:
                h_pred = float(self.h[r, c])

            if np.isfinite(h_pred) and abs(z_med - h_pred) >= p.gate:
                # Not a surface candidate: it stays in the occupancy grid only.
                continue

            if not self._initialised[r, c]:
                self.h[r, c] = z_med
                self.var[r, c] = var_meas
            else:
                var_prior = float(self.var[r, c])
                k = var_prior / (var_prior + var_meas)
                self.h[r, c] = (1.0 - k) * float(self.h[r, c]) + k * z_med
                self.var[r, c] = float(np.clip((1.0 - k) * var_prior, p.var_min, p.var_max))

            self._initialised[r, c] = True
            self.hits[r, c] = min(int(self.hits[r, c]) + 1, np.iinfo(np.uint16).max)
            self.last_update_ns[r, c] = now_ns
            updated += 1
        return updated

    # -- queries ------------------------------------------------------------ #

    def _fill(self) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Height/hits/last-update with small holes inherited from the nearest cell.

        Only holes within ``max_gap_fill_cells`` are filled, and the companion
        arrays are inherited alongside the height, so a filled cell is treated
        exactly like the measurement it came from -- it does not invent a new
        surface or a new timestamp.
        """
        mask = np.isfinite(self.h)
        if not mask.any():
            return self.h, self.hits, self.last_update_ns, self.var, mask
        if mask.all():
            return self.h, self.hits, self.last_update_ns, self.var, mask

        dist, (ir, ic) = distance_transform_edt(~mask, return_indices=True)
        ok = dist <= self.params.max_gap_fill_cells
        h = np.where(ok, self.h[ir, ic], np.nan).astype(np.float32)
        hits = np.where(ok, self.hits[ir, ic], 0).astype(np.uint16)
        last = np.where(ok, self.last_update_ns[ir, ic], 0).astype(np.int64)
        var = np.where(ok, self.var[ir, ic], np.nan).astype(np.float32)
        return h, hits, last, var, ok

    def age_s(self, now_ns: int) -> np.ndarray:
        _, _, last, _, ok = self._fill()
        age = (now_ns - last).astype(np.float64) / 1e9
        age[~ok] = np.inf
        return age

    def effective_var(self, now_ns: int) -> np.ndarray:
        """Measurement variance inflated by age. Decay is time-based, not frame-based."""
        _, _, _, var, _ = self._fill()
        age = self.age_s(now_ns)
        return var + self.params.q_decay * age

    def known_mask(self, now_ns: int) -> np.ndarray:
        p = self.params
        _, hits, last, var, ok = self._fill()
        age = (now_ns - last).astype(np.float64) / 1e9
        eff = np.nan_to_num(var, nan=np.inf) + p.q_decay * np.maximum(age, 0.0)
        return ok & (age < p.fresh_max_s) & (hits >= p.min_hits) & (eff < p.var_max)

    # -- derivatives -------------------------------------------------------- #

    def _filled(self) -> np.ndarray:
        """Height with NaN replaced by 0 and a validity mask (after gap filling)."""
        h, _, _, _, ok = self._fill()
        return np.where(ok, h, 0.0).astype(np.float64), ok

    def slope_deg(self, min_valid: int = 5) -> np.ndarray:
        """3x3 least-squares plane fit on a median-filtered surface.

        The median filter is what separates a *sustained incline* from a
        *one-cell lip*: a 2-4 cm lip at the foot of a ramp produced a fictitious
        >28 deg slope and made a climbable ramp lethal, while a real 30 deg ramp
        has the same per-cell rise. Filtering by shape, not by threshold, fixes
        the lip without blinding the slope test.
        """
        h, valid = self._filled()
        h = median_filter(h, size=5, mode="nearest")
        res = self.params.resolution
        dx = np.array([[-1.0, 0.0, 1.0]] * 3, float)
        dy = np.array([[-1.0] * 3, [0.0] * 3, [1.0] * 3], float)
        cnt = uniform_filter(valid.astype(float), size=3, mode="constant") * 9.0
        # Sum of dx*z over the 3x3 window, divided by sum(dx^2)=6.
        gx = np.zeros_like(h)
        gy = np.zeros_like(h)
        # np.roll(a, s)[r] == a[r - s], so to read the neighbour at offset
        # (i-1, j-1) we must roll by -(i-1) == 1-i.
        for i in range(3):
            for j in range(3):
                shifted = np.roll(np.roll(h, 1 - i, axis=0), 1 - j, axis=1)
                gx += dx[i, j] * shifted
                gy += dy[i, j] * shifted
        gx /= 6.0
        gy /= 6.0
        slope = np.degrees(np.arctan(np.hypot(gx / res, gy / res)))
        slope[cnt < min_valid] = np.nan
        return slope

    def step_rise_and_drop(self) -> tuple[np.ndarray, np.ndarray]:
        """4-neighbour step metrics: the riser height, not a diagonal artefact."""
        h, valid = self._filled()
        rise = np.full(self.dims, -np.inf)
        drop = np.full(self.dims, -np.inf)
        for axis in (0, 1):
            for shift in (1, -1):
                nb = np.roll(h, shift, axis=axis)
                nb_valid = np.roll(valid, shift, axis=axis)
                both = valid & nb_valid
                diff = nb - h
                rise = np.where(both, np.maximum(rise, diff), rise)
                drop = np.where(both, np.maximum(drop, -diff), drop)
        rise[~np.isfinite(rise)] = np.nan
        drop[~np.isfinite(drop)] = np.nan
        return np.clip(rise, 0, None), np.clip(drop, 0, None)

    @property
    def native_h(self) -> np.ndarray:
        return self.h

    def roughness(self, size: int = 5) -> np.ndarray:
        """High-pass residual RMS. Planar trends (ramps) are removed, gravel is kept."""
        h, valid = self._filled()
        v = valid.astype(float)
        num = uniform_filter(h * v, size=size, mode="constant")
        den = uniform_filter(v, size=size, mode="constant")
        smooth = np.divide(num, den, out=np.zeros_like(num), where=den > 1e-6)
        resid = np.where(valid, h - smooth, 0.0)
        num2 = uniform_filter(resid * resid * v, size=size, mode="constant")
        num2 = np.clip(num2, 0.0, None)  # guard against tiny negative round-off
        rms = np.sqrt(np.divide(num2, den, out=np.full_like(num2, np.nan), where=den > 1e-6))
        rms[den < 0.5] = np.nan
        return rms

    # -- rolling window ----------------------------------------------------- #

    def recentre(self, new_origin_xy: np.ndarray) -> None:
        """Shift the window by whole cells, zeroing the newly exposed border."""
        new_origin = np.asarray(new_origin_xy, float)
        shift_cells = np.round((new_origin - self.origin) / self.params.resolution).astype(int)
        if np.all(shift_cells == 0):
            return
        for name in ("h", "var", "last_update_ns", "hits", "_initialised"):
            arr = getattr(self, name)
            setattr(self, name, np.roll(arr, tuple(-shift_cells), axis=(0, 1)))
            if shift_cells[0] > 0:
                setattr(self, name, self._zero_rows(getattr(self, name), slice(0, shift_cells[0]), 0))
            elif shift_cells[0] < 0:
                setattr(self, name, self._zero_rows(getattr(self, name), slice(shift_cells[0], None), 0))
            if shift_cells[1] > 0:
                setattr(self, name, self._zero_rows(getattr(self, name), slice(0, shift_cells[1]), 1))
            elif shift_cells[1] < 0:
                setattr(self, name, self._zero_rows(getattr(self, name), slice(shift_cells[1], None), 1))
        self.origin = new_origin

    def _zero_rows(self, arr: np.ndarray, sl: slice, axis: int) -> np.ndarray:
        idx = [slice(None), slice(None)]
        idx[axis] = sl
        fill = False if arr.dtype == bool else (np.nan if np.issubdtype(arr.dtype, np.floating) else 0)
        arr[tuple(idx)] = fill
        return arr
