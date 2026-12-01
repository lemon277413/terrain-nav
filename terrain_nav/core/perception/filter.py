"""Point-cloud filtering: self-body removal, range crop, voxel downsampling."""

from __future__ import annotations

import numpy as np


def crop_range(points: np.ndarray, min_range: float = 0.15, max_range: float = 6.0) -> np.ndarray:
    pts = np.atleast_2d(np.asarray(points, float))
    if pts.size == 0:
        return np.zeros((0, 3), np.float32)
    r = np.linalg.norm(pts, axis=1)
    keep = (r >= min_range) & (r <= max_range)
    return pts[keep]


def remove_self(
    points: np.ndarray,
    box_min: np.ndarray,
    box_max: np.ndarray,
) -> np.ndarray:
    """Drop points inside the robot's own bounding box (legs, trunk)."""
    pts = np.atleast_2d(np.asarray(points, float))
    if pts.size == 0:
        return np.zeros((0, 3), np.float32)
    lo = np.asarray(box_min, float)
    hi = np.asarray(box_max, float)
    inside = np.all((pts >= lo) & (pts <= hi), axis=1)
    return pts[~inside]


def remove_below(points: np.ndarray, z_min: float) -> np.ndarray:
    pts = np.atleast_2d(np.asarray(points, float))
    if pts.size == 0:
        return np.zeros((0, 3), np.float32)
    return pts[pts[:, 2] >= z_min]


def voxel_downsample(points: np.ndarray, voxel: float) -> np.ndarray:
    """One representative point per voxel (keeps the centroid of each voxel)."""
    pts = np.atleast_2d(np.asarray(points, float))
    if pts.size == 0 or voxel <= 0:
        return pts
    keys = np.floor(pts / voxel).astype(np.int64)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)
    n = int(inverse.max()) + 1
    out = np.zeros((n, 3), float)
    np.add.at(out, inverse, pts)
    counts = np.bincount(inverse, minlength=n).astype(float)[:, None]
    return (out / counts).astype(np.float32)


def limit_points(points: np.ndarray, max_points: int, rng: np.random.Generator | None = None) -> np.ndarray:
    pts = np.atleast_2d(np.asarray(points, float))
    if len(pts) <= max_points:
        return pts
    gen = rng or np.random.default_rng(0)
    sel = gen.choice(len(pts), size=max_points, replace=False)
    return pts[sel]


def filter_cloud(
    points: np.ndarray,
    *,
    min_range: float = 0.15,
    max_range: float = 6.0,
    self_box: tuple[np.ndarray, np.ndarray] | None = None,
    voxel: float = 0.05,
    max_points: int = 20000,
    rng: np.random.Generator | None = None,
) -> np.ndarray:
    pts = crop_range(points, min_range, max_range)
    if self_box is not None:
        pts = remove_self(pts, self_box[0], self_box[1])
    if voxel > 0:
        pts = voxel_downsample(pts, voxel)
    return limit_points(pts, max_points, rng)
