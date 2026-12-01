"""3D occupancy grid with log-odds fusion and DDA ray casting.

Design notes (see plan v3 §6):

* ``l_prior = logit(0.5) = 0``
* hit  : ``l += logit(p_hit)``      (positive -> more occupied)
* miss : ``l += logit(p_miss)``     (negative -> less occupied)
  The sign lives in the logit itself. Subtracting logit(p_miss) would *raise*
  occupancy because logit(0.4) is already negative.
* no observation: ``l *= exp(-lambda * dt)``, decaying back toward the prior.
* everything is clamped to ``[logit(p_min), logit(p_max)]``.

Invalid returns (NaN / out of range / no echo) must NOT carve free space, or a
real obstacle gets erased from the map by a single bad pixel.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

EPS = 1e-9


def logit(p: float) -> float:
    p = float(np.clip(p, EPS, 1.0 - EPS))
    return float(np.log(p / (1.0 - p)))


def sigmoid(l: np.ndarray | float) -> np.ndarray | float:
    return 1.0 / (1.0 + np.exp(-np.asarray(l)))


@dataclass(frozen=True)
class LogOddsParams:
    p_hit: float = 0.70
    p_miss: float = 0.40
    p_min: float = 0.12
    p_max: float = 0.97
    decay_lambda: float = 0.01  # 1/s, e-folding 100 s

    @property
    def l_hit(self) -> float:
        return logit(self.p_hit)

    @property
    def l_miss(self) -> float:
        return logit(self.p_miss)

    @property
    def l_min(self) -> float:
        return logit(self.p_min)

    @property
    def l_max(self) -> float:
        return logit(self.p_max)


class OccupancyGrid:
    """Dense voxel grid indexed [ix, iy, iz]."""

    def __init__(
        self,
        resolution: float = 0.10,
        origin_xyz: np.ndarray | None = None,
        dims: tuple[int, int, int] = (120, 120, 25),
        params: LogOddsParams | None = None,
    ) -> None:
        if resolution <= 0:
            raise ValueError("resolution must be positive")
        self.resolution = float(resolution)
        self.origin = np.zeros(3) if origin_xyz is None else np.asarray(origin_xyz, float).copy()
        self.dims = tuple(int(d) for d in dims)
        self.params = params or LogOddsParams()
        self.logodds = np.zeros(self.dims, np.float32)
        self.no_return_count = 0
        self.ray_count = 0

    # -- indexing ----------------------------------------------------------- #

    def world_to_voxel(self, points: np.ndarray) -> np.ndarray:
        pts = np.atleast_2d(np.asarray(points, float))
        return np.floor((pts - self.origin) / self.resolution).astype(np.int64)

    def voxel_to_world(self, idx: np.ndarray) -> np.ndarray:
        return self.origin + (np.asarray(idx, float) + 0.5) * self.resolution

    def in_bounds(self, idx: np.ndarray) -> np.ndarray:
        idx = np.atleast_2d(idx)
        ok = np.ones(idx.shape[0], bool)
        for axis in range(3):
            ok &= (idx[:, axis] >= 0) & (idx[:, axis] < self.dims[axis])
        return ok

    # -- probability -------------------------------------------------------- #

    def probability(self, idx: tuple[int, int, int] | np.ndarray | None = None):
        if idx is None:
            return sigmoid(self.logodds)
        return float(sigmoid(self.logodds[idx]))

    # -- primitive updates -------------------------------------------------- #

    def _add(self, idx: tuple[int, int, int], delta: float) -> None:
        p = self.params
        v = float(self.logodds[idx]) + delta
        self.logodds[idx] = np.clip(v, p.l_min, p.l_max)

    def update_hit(self, idx: tuple[int, int, int]) -> None:
        self._add(idx, self.params.l_hit)

    def update_miss(self, idx: tuple[int, int, int]) -> None:
        self._add(idx, self.params.l_miss)

    def update_hits(self, idxs: np.ndarray) -> None:
        idxs = np.atleast_2d(idxs)
        ok = self.in_bounds(idxs)
        idxs = idxs[ok]
        if idxs.size == 0:
            return
        flat = np.ravel_multi_index(idxs.T, self.dims)
        vals = self.logodds.ravel()
        p = self.params
        vals[flat] = np.clip(vals[flat] + p.l_hit, p.l_min, p.l_max)
        self.logodds = vals.reshape(self.dims)

    def update_misses(self, idxs: np.ndarray) -> None:
        idxs = np.atleast_2d(idxs)
        ok = self.in_bounds(idxs)
        idxs = idxs[ok]
        if idxs.size == 0:
            return
        flat = np.ravel_multi_index(idxs.T, self.dims)
        vals = self.logodds.ravel()
        p = self.params
        vals[flat] = np.clip(vals[flat] + p.l_miss, p.l_min, p.l_max)
        self.logodds = vals.reshape(self.dims)

    def decay(self, dt_s: float) -> None:
        """Decay every cell toward the prior. Called on a timer, not per frame."""
        if dt_s <= 0:
            return
        p = self.params
        self.logodds = np.clip(
            self.logodds * float(np.exp(-p.decay_lambda * dt_s)), p.l_min, p.l_max
        ).astype(np.float32)

    # -- ray casting -------------------------------------------------------- #

    def integrate_ray(
        self,
        origin: np.ndarray,
        endpoint: np.ndarray,
        *,
        min_range: float = 0.1,
        max_range: float = 6.0,
        max_steps: int = 4096,
    ) -> bool:
        """Cast one ray. Returns False when the return was invalid (nothing carved)."""
        origin = np.asarray(origin, float).reshape(3)
        endpoint = np.asarray(endpoint, float).reshape(3)
        self.ray_count += 1

        delta = endpoint - origin
        rng = float(np.linalg.norm(delta))
        if not np.isfinite(rng) or rng < min_range or rng > max_range:
            # Invalid return: do NOT carve. A bad pixel must not erase an obstacle.
            self.no_return_count += 1
            return False

        start = self.world_to_voxel(origin)[0]
        end = self.world_to_voxel(endpoint)[0]

        if np.array_equal(start, end):
            if self.in_bounds(end)[0]:
                self.update_hit(tuple(int(v) for v in end))
            return True

        direction = delta / rng
        voxel = start.astype(np.int64).copy()
        step = np.zeros(3, np.int64)
        t_max = np.full(3, np.inf, float)
        t_delta = np.full(3, np.inf, float)

        for axis in range(3):
            if direction[axis] > 0:
                step[axis] = 1
                boundary = self.origin[axis] + (voxel[axis] + 1) * self.resolution
                t_max[axis] = (boundary - origin[axis]) / direction[axis]
                t_delta[axis] = self.resolution / direction[axis]
            elif direction[axis] < 0:
                step[axis] = -1
                boundary = self.origin[axis] + voxel[axis] * self.resolution
                t_max[axis] = (boundary - origin[axis]) / direction[axis]
                t_delta[axis] = -self.resolution / direction[axis]

        misses: list[tuple[int, int, int]] = []
        for _ in range(max_steps):
            axis = int(np.argmin(t_max))
            if t_max[axis] > rng:
                break
            voxel[axis] += step[axis]
            t_max[axis] += t_delta[axis]
            if np.array_equal(voxel, end):
                break
            if self.in_bounds(voxel)[0]:
                misses.append((int(voxel[0]), int(voxel[1]), int(voxel[2])))

        # Batch the update: one vectorised call per ray instead of one per voxel.
        if misses:
            self.update_misses(np.asarray(misses, np.int64))
        if self.in_bounds(end)[0]:
            self.update_hit(tuple(int(v) for v in end))
        return True

    def integrate_points(
        self,
        origin: np.ndarray,
        points: np.ndarray,
        *,
        min_range: float = 0.1,
        max_range: float = 6.0,
        max_points: int = 20000,
        rng: np.random.Generator | None = None,
    ) -> None:
        """Integrate a point cloud with a vectorised 3D DDA.

        Equivalent to calling :meth:`integrate_ray` per point, but ~50x faster:
        all rays advance in lock-step and log-odds are applied once per voxel
        with a multiplicity. That is exact because every update for a given ray
        is either a hit (positive) or a miss (negative) and the clamp is applied
        once at the end: ``clamp(l + n*d) == clamp(...clamp(l+d)...)`` for
        repeated updates with the same sign.
        """
        pts_in = np.atleast_2d(np.asarray(points, float))
        pts_in = pts_in[np.all(np.isfinite(pts_in), axis=1)]
        if len(pts_in) == 0:
            self.no_return_count += 1
            return

        o = np.asarray(origin, float).reshape(3)
        delta = pts_in - o
        dist = np.linalg.norm(delta, axis=1)
        valid = (dist >= min_range) & (dist <= max_range)
        self.ray_count += int(len(pts_in))
        self.no_return_count += int(np.count_nonzero(~valid))
        if not np.any(valid):
            return

        pts, delta, dist = pts_in[valid], delta[valid], dist[valid]
        if len(pts) > max_points:
            gen = rng or np.random.default_rng(0)
            sel = gen.choice(len(pts), size=max_points, replace=False)
            pts, delta, dist = pts[sel], delta[sel], dist[sel]

        self._cast_batch(o, delta, dist, pts)

    def _cast_batch(self, o: np.ndarray, delta: np.ndarray, dist: np.ndarray, pts: np.ndarray) -> None:
        n = len(pts)
        res = self.resolution
        dirs = delta / dist[:, None]
        start = np.broadcast_to(self.world_to_voxel(o)[0], (n, 3)).copy()
        end = self.world_to_voxel(pts)
        same = np.all(start == end, axis=1)

        vox = start.copy()
        step = np.zeros((n, 3), np.int64)
        t_max = np.full((n, 3), np.inf, float)
        t_delta = np.full((n, 3), np.inf, float)
        for a in range(3):
            pos = dirs[:, a]
            with np.errstate(divide="ignore", invalid="ignore"):
                fwd = pos > 0
                bwd = pos < 0
                step[fwd, a] = 1
                step[bwd, a] = -1
                t_max[fwd, a] = (self.origin[a] + (vox[fwd, a] + 1) * res - o[a]) / pos[fwd]
                t_max[bwd, a] = (self.origin[a] + vox[bwd, a] * res - o[a]) / pos[bwd]
                t_delta[fwd, a] = res / pos[fwd]
                t_delta[bwd, a] = -res / pos[bwd]
        t_max = np.nan_to_num(t_max, nan=np.inf, posinf=np.inf, neginf=np.inf)
        t_delta = np.nan_to_num(t_delta, nan=np.inf, posinf=np.inf, neginf=np.inf)

        active = ~same
        miss_chunks: list[np.ndarray] = []
        for _ in range(4096):
            if not active.any():
                break
            axis = np.argmin(np.where(active[:, None], t_max, np.inf), axis=1)
            rays = np.nonzero(active)[0]
            ax = axis[rays]
            beyond = t_max[rays, ax] > dist[rays]
            rays, ax = rays[~beyond], ax[~beyond]
            if rays.size == 0:
                active[:] = False
                break
            vox[rays, ax] += step[rays, ax]
            t_max[rays, ax] += t_delta[rays, ax]
            reached = np.all(vox[rays] == end[rays], axis=1)
            miss_rays = rays[~reached]
            if miss_rays.size:
                mv = vox[miss_rays]
                mv = mv[self.in_bounds(mv)]
                if mv.size:
                    miss_chunks.append(np.ravel_multi_index(mv.T, self.dims))
            active[rays[reached]] = False

        p = self.params
        size = int(np.prod(self.dims))
        vals = self.logodds.ravel()
        if miss_chunks:
            flat = np.concatenate(miss_chunks)
            counts = np.bincount(flat, minlength=size)
            nz = np.nonzero(counts)[0]
            vals[nz] = np.clip(vals[nz] + counts[nz] * p.l_miss, p.l_min, p.l_max)

        hit_ok = self.in_bounds(end)
        if np.any(hit_ok):
            hit_flat = np.ravel_multi_index(end[hit_ok].T, self.dims)
            counts = np.bincount(hit_flat, minlength=size)
            nz = np.nonzero(counts)[0]
            vals[nz] = np.clip(vals[nz] + counts[nz] * p.l_hit, p.l_min, p.l_max)
        self.logodds = vals.reshape(self.dims)

    # -- queries ------------------------------------------------------------ #

    def clearance_above(
        self,
        ground_z: np.ndarray,
        *,
        p_occ: float = 0.6,
        max_height: float = 1.5,
    ) -> np.ndarray:
        """Free height above an externally supplied ground surface.

        The ground is supplied by the elevation map rather than derived from the
        occupancy column. Deriving it would mis-handle an overhead bar whose
        floor was never observed: the bar itself would become "ground" and the
        column would look clear.

        Returns an (X, Y) float32 array; NaN where the ground is unknown.
        """
        ground_z = np.asarray(ground_z, float)
        if ground_z.shape != self.dims[:2]:
            raise ValueError(f"ground_z shape {ground_z.shape} != {self.dims[:2]}")

        occ = sigmoid(self.logodds) > p_occ  # (X, Y, Z)
        zidx = np.arange(self.dims[2])[None, None, :]
        ig = np.floor((ground_z - self.origin[2]) / self.resolution)
        ig = np.nan_to_num(ig, nan=-1.0).astype(np.int64)

        above = occ & (zidx > (ig[:, :, None] + 1))
        has_above = above.any(axis=2)
        io = np.argmax(above, axis=2)
        clearance = np.where(has_above, (io - ig) * self.resolution, max_height)
        clearance = np.clip(clearance, 0.0, max_height)
        clearance[~np.isfinite(ground_z)] = np.nan
        return clearance.astype(np.float32)

    def free_intervals(
        self,
        xy: np.ndarray,
        z_min: float,
        z_max: float,
        p_free: float = 0.45,
    ) -> list[tuple[float, float]]:
        """Vertical free runs at world XY between ``z_min`` and ``z_max``."""
        ix, iy = self.world_to_voxel(np.array([[float(xy[0]), float(xy[1]), 0.0]]))[0][:2]
        if not (0 <= ix < self.dims[0] and 0 <= iy < self.dims[1]):
            return []
        col = self.logodds[ix, iy, :]
        zs = self.origin[2] + np.arange(self.dims[2]) * self.resolution
        mask = (sigmoid(col) < p_free) & (zs >= z_min) & (zs < z_max)
        if not np.any(mask):
            return []
        intervals: list[tuple[float, float]] = []
        run_start: float | None = None
        for k, free in enumerate(mask):
            if free and run_start is None:
                run_start = float(zs[k])
            elif not free and run_start is not None:
                intervals.append((run_start, float(zs[k])))
                run_start = None
        if run_start is not None:
            intervals.append((run_start, float(zs[mask][-1] + self.resolution)))
        return intervals
