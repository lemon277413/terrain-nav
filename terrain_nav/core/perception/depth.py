"""Depth images -> body-frame point clouds.

Two encodings must be supported because the real DDS stream's encoding is
unverified (plan v3 §16 R4):

* ``16UC1`` -- millimetres, ``depth_scale = 0.001``
* ``32FC1`` -- metres, ``depth_scale = 1.0``

Invalid pixels are dropped, never filled. A filled "far" pixel becomes a phantom
free-space observation that erases real obstacles.

The optical frame follows REP-105 (z forward, x right, y down), so a fixed
rotation maps it into the REP-103 body frame (x forward, y left, z up).
"""

from __future__ import annotations

import numpy as np

from terrain_nav.core.types import SensorFrame

# Columns are the optical axes expressed in the body frame.
OPTICAL_TO_BODY = np.array(
    [
        [0.0, 0.0, 1.0],  # body x = optical z  (forward)
        [-1.0, 0.0, 0.0],  # body y = -optical x (left)
        [0.0, -1.0, 0.0],  # body z = -optical y (up)
    ]
)

DEFAULT_DEPTH_SCALE = {"16UC1": 0.001, "32FC1": 1.0, "64FC1": 1.0}


def depth_scale_for(encoding: str) -> float:
    try:
        return DEFAULT_DEPTH_SCALE[encoding]
    except KeyError as exc:
        raise ValueError(f"unsupported depth encoding: {encoding}") from exc


def to_metres(depth: np.ndarray, encoding: str, depth_scale: float | None = None) -> np.ndarray:
    scale = depth_scale_for(encoding) if depth_scale is None else float(depth_scale)
    return np.asarray(depth, np.float32) * scale


def backproject(
    depth_m: np.ndarray,
    K: np.ndarray,
    *,
    min_range: float = 0.1,
    max_range: float = 6.0,
) -> np.ndarray:
    """Return (N,3) points in the optical frame, invalid pixels removed."""
    depth_m = np.asarray(depth_m, np.float32)
    h, w = depth_m.shape
    fx, fy = float(K[0, 0]), float(K[1, 1])
    cx, cy = float(K[0, 2]), float(K[1, 2])
    if fx <= 0 or fy <= 0:
        raise ValueError("invalid intrinsics")

    valid = np.isfinite(depth_m) & (depth_m >= min_range) & (depth_m <= max_range)
    if not np.any(valid):
        return np.zeros((0, 3), np.float32)

    vs, us = np.nonzero(valid)
    z = depth_m[vs, us]
    x = (us.astype(np.float32) - cx) * z / fx
    y = (vs.astype(np.float32) - cy) * z / fy
    return np.column_stack([x, y, z]).astype(np.float32)


def optical_to_body(points_optical: np.ndarray, T_body_sensor: np.ndarray | None = None) -> np.ndarray:
    pts = np.atleast_2d(np.asarray(points_optical, float))
    if pts.size == 0:
        return np.zeros((0, 3), np.float32)
    R = OPTICAL_TO_BODY if T_body_sensor is None else np.asarray(T_body_sensor, float)[:3, :3]
    t = np.zeros(3) if T_body_sensor is None else np.asarray(T_body_sensor, float)[:3, 3]
    return (R @ pts.T).T + t


def frame_to_points(frame: SensorFrame) -> np.ndarray:
    """Convert a depth SensorFrame into (N,3) body-frame points."""
    if frame.kind != "depth":
        raise ValueError(f"frame kind {frame.kind!r} is not depth")
    if frame.data is None or frame.K is None:
        return np.zeros((0, 3), np.float32)
    depth_m = to_metres(frame.data, frame.encoding, frame.depth_scale)
    pts_opt = backproject(depth_m, frame.K, min_range=frame.min_range, max_range=frame.max_range)
    return optical_to_body(pts_opt, frame.T_body_sensor)


def body_to_world(points_body: np.ndarray, pose_xyyaw: np.ndarray, height: float = 0.0) -> np.ndarray:
    """Transform body points into the world frame (yaw only, plus a z offset)."""
    pts = np.atleast_2d(np.asarray(points_body, float))
    if pts.size == 0:
        return np.zeros((0, 3), np.float32)
    yaw = float(pose_xyyaw[2])
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    t = np.array([pose_xyyaw[0], pose_xyyaw[1], height], float)
    return (R @ pts.T).T + t
