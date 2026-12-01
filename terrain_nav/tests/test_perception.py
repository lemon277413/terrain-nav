"""Unit tests for depth back-projection and point-cloud filtering."""

from __future__ import annotations

import numpy as np
import pytest

from terrain_nav.core.perception.depth import (
    OPTICAL_TO_BODY,
    body_to_world,
    depth_scale_for,
    frame_to_points,
    optical_to_body,
    to_metres,
)
from terrain_nav.core.perception.filter import (
    crop_range,
    filter_cloud,
    limit_points,
    remove_self,
    voxel_downsample,
)
from terrain_nav.core.types import OPTICAL_TO_BODY_4, SensorFrame

K = np.array([[100.0, 0.0, 320.0], [0.0, 100.0, 240.0], [0.0, 0.0, 1.0]])


# --------------------------------------------------------------------------- #
# encoding
# --------------------------------------------------------------------------- #


def test_depth_scale_defaults():
    assert depth_scale_for("16UC1") == pytest.approx(0.001)
    assert depth_scale_for("32FC1") == pytest.approx(1.0)


def test_unknown_encoding_raises():
    with pytest.raises(ValueError):
        depth_scale_for("rgb8")


def test_16uc1_is_converted_to_metres():
    raw = np.array([[1000, 2000]], np.uint16)
    m = to_metres(raw, "16UC1")
    assert np.allclose(m, [[1.0, 2.0]])


# --------------------------------------------------------------------------- #
# back-projection
# --------------------------------------------------------------------------- #


def test_principal_point_projects_on_the_axis():
    depth = np.full((480, 640), np.nan, np.float32)
    depth[240, 320] = 2.0
    pts = frame_to_points(
        SensorFrame(
            sensor_id="front_depth",
            sequence_id=0,
            sensor_stamp_ns=0,
            receive_stamp_ns=0,
            kind="depth",
            encoding="32FC1",
            data=depth,
            K=K,
            min_range=0.1,
            max_range=6.0,
        )
    )
    assert pts.shape == (1, 3)
    # Optical frame: (0, 0, 2). Body frame: x forward -> (2, 0, 0).
    assert pts[0] == pytest.approx([2.0, 0.0, 0.0], abs=1e-5)


def test_optical_to_body_axes():
    pts = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
    body = optical_to_body(pts)
    assert body[0] == pytest.approx([1.0, 0.0, 0.0])  # forward
    assert body[1] == pytest.approx([0.0, -1.0, 0.0])  # right
    assert body[2] == pytest.approx([0.0, 0.0, -1.0])  # down


def test_optical_to_body_is_rotation():
    assert np.allclose(OPTICAL_TO_BODY @ OPTICAL_TO_BODY.T, np.eye(3), atol=1e-12)
    assert np.linalg.det(OPTICAL_TO_BODY) == pytest.approx(1.0)


def test_invalid_pixels_are_dropped_not_filled():
    depth = np.full((4, 4), np.nan, np.float32)
    depth[1, 1] = 1.0
    depth[2, 2] = 0.0  # zero means no return
    depth[3, 3] = 100.0  # beyond max range
    frame = SensorFrame(
        sensor_id="d", sequence_id=0, sensor_stamp_ns=0, receive_stamp_ns=0,
        kind="depth", encoding="32FC1", data=depth, K=K, min_range=0.1, max_range=6.0,
    )
    pts = frame_to_points(frame)
    assert pts.shape == (1, 3)


def test_translation_in_extrinsics_is_applied():
    depth = np.full((480, 640), np.nan, np.float32)
    depth[240, 320] = 1.0
    # A calibrated mount is a body offset composed with the optical->body rotation.
    T = np.eye(4)
    T[:3, 3] = [0.2, 0.0, 0.3]
    T = T @ OPTICAL_TO_BODY_4
    frame = SensorFrame(
        sensor_id="d", sequence_id=0, sensor_stamp_ns=0, receive_stamp_ns=0,
        kind="depth", encoding="32FC1", data=depth, K=K, T_body_sensor=T,
    )
    pts = frame_to_points(frame)
    assert pts[0] == pytest.approx([1.2, 0.0, 0.3], abs=1e-5)


def test_body_to_world_yaw():
    pts = np.array([[1.0, 0.0, 0.0]])
    world = body_to_world(pts, np.array([0.0, 0.0, np.pi / 2]), height=0.5)
    assert world[0] == pytest.approx([0.0, 1.0, 0.5], abs=1e-6)


# --------------------------------------------------------------------------- #
# filters
# --------------------------------------------------------------------------- #


def test_crop_range():
    pts = np.array([[0.05, 0, 0], [1.0, 0, 0], [10.0, 0, 0]])
    out = crop_range(pts, 0.15, 6.0)
    assert len(out) == 1


def test_remove_self():
    pts = np.array([[0, 0, 0], [0.2, 0, 0], [2.0, 0, 0]])
    out = remove_self(pts, np.array([-0.4, -0.3, -0.1]), np.array([0.4, 0.3, 0.2]))
    assert len(out) == 1
    assert out[0][0] == pytest.approx(2.0)


def test_voxel_downsample_reduces_and_keeps_centroid():
    rng = np.random.default_rng(0)
    pts = rng.normal(size=(1000, 3)) * 0.02
    out = voxel_downsample(pts, 0.05)
    assert len(out) < len(pts)
    assert np.allclose(out.mean(axis=0), pts.mean(axis=0), atol=0.02)


def test_limit_points():
    pts = np.zeros((100, 3))
    assert len(limit_points(pts, 10)) == 10
    assert len(limit_points(pts, 1000)) == 100


def test_filter_cloud_pipeline():
    rng = np.random.default_rng(1)
    pts = rng.uniform(-3, 3, size=(5000, 3))
    pts[:50] = 0.0  # inside the self box
    out = filter_cloud(
        pts,
        min_range=0.15,
        max_range=5.0,
        self_box=(np.array([-0.4, -0.3, -0.1]), np.array([0.4, 0.3, 0.2])),
        voxel=0.1,
        max_points=500,
    )
    assert 0 < len(out) <= 500
    assert not any(np.allclose(p, 0.0) for p in out[:5])
