"""Unit tests for MapICP and PoseEstimator.

There are no real-robot measurements here. These tests only prove the estimator
behaves correctly on synthetic data and that it REJECTS bad fits instead of
silently applying them.
"""

from __future__ import annotations

import numpy as np
import pytest

from terrain_nav.core.perception.pose import (
    ICPConfig,
    MapICP,
    PoseEstimator,
    PoseEstimatorConfig,
    _best_fit_2d,
)
from terrain_nav.core.types import RawTelemetry


def make_map(n: int = 400, seed: int = 0) -> np.ndarray:
    rng = np.random.default_rng(seed)
    xy = rng.uniform(-2.0, 2.0, size=(n, 2))
    z = 0.2 * np.sin(1.5 * xy[:, 0]) + 0.15 * np.cos(1.2 * xy[:, 1])
    return np.column_stack([xy, z])


def rot(yaw: float) -> np.ndarray:
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


# --------------------------------------------------------------------------- #
# weighted best fit
# --------------------------------------------------------------------------- #


def test_best_fit_recovers_exact_transform():
    src = np.array([[0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0]])
    yaw = np.deg2rad(15.0)
    t = np.array([0.3, -0.2])
    dst = (rot(yaw) @ src.T).T + t
    est, rms, _ = _best_fit_2d(src, dst)
    assert est[0] == pytest.approx(t[0], abs=1e-9)
    assert est[1] == pytest.approx(t[1], abs=1e-9)
    assert est[2] == pytest.approx(yaw, abs=1e-9)
    assert rms == pytest.approx(0.0, abs=1e-9)


def test_best_fit_weights_change_the_result():
    src = np.array([[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]])
    dst = src.copy()
    dst[0] += [0.5, 0.0]  # one gross outlier
    unweighted, _, _ = _best_fit_2d(src, dst)
    weighted, _, _ = _best_fit_2d(src, dst, np.array([0.0, 1.0, 1.0]))
    assert not np.allclose(unweighted[:2], weighted[:2])


# --------------------------------------------------------------------------- #
# ICP
# --------------------------------------------------------------------------- #


def test_icp_recovers_known_offset():
    m = make_map()
    icp = MapICP()
    icp.set_map(m)

    idx = np.arange(0, len(m), 2)
    yaw = np.deg2rad(-4.0)
    t = np.array([0.12, -0.07])
    scan = (rot(yaw) @ m[idx, :2].T).T + t
    scan = np.column_stack([scan, m[idx, 2]])

    res = icp.align(scan, np.zeros(3))
    assert res.valid, res.reason
    # The correction must undo the applied transform.
    assert res.transform_xyyaw[2] == pytest.approx(-yaw, abs=np.deg2rad(0.5))
    assert res.rms_m < 0.03
    assert res.inlier_ratio > 0.6


def test_icp_rejects_empty_map():
    icp = MapICP()
    res = icp.align(make_map(), np.zeros(3))
    assert not res.valid
    assert res.reason == "empty map"


def test_icp_rejects_when_far_outside_the_map():
    m = make_map()
    icp = MapICP()
    icp.set_map(m)
    scan = m.copy()
    scan[:, :2] += np.array([20.0, 20.0])  # nowhere near the map
    res = icp.align(scan, np.zeros(3))
    assert not res.valid


def test_icp_rejects_implausible_jump():
    m = make_map()
    icp = MapICP(ICPConfig(max_translation_jump_m=0.01))
    icp.set_map(m)
    scan = m.copy()
    scan[:, :2] += np.array([0.15, 0.0])
    res = icp.align(scan, np.zeros(3))
    assert not res.valid
    assert "jump" in res.reason


def test_icp_rejects_unstructured_cloud():
    m = make_map()
    icp = MapICP()
    icp.set_map(m)
    rng = np.random.default_rng(3)
    scan = np.column_stack([rng.uniform(-1, 1, (100, 2)), np.zeros(100)])
    res = icp.align(scan, np.zeros(3))
    # Random points cannot align well; either no correspondences or a bad fit.
    assert not res.valid


# --------------------------------------------------------------------------- #
# PoseEstimator
# --------------------------------------------------------------------------- #


def test_map_icp_is_off_by_default():
    est = PoseEstimator()
    est.reset(np.zeros(3))
    out = est.correct(make_map())
    assert out.source == "dead_reckoning"
    assert out.valid


def test_confidence_decays_without_fixes():
    est = PoseEstimator(PoseEstimatorConfig(confidence_decay_per_s=0.5))
    est.reset(np.zeros(3))
    tel = RawTelemetry(stamp_ns=0, vel_body=np.zeros(3), omega_body=np.zeros(3))
    for _ in range(10):
        est.predict(tel, 0.1)
    assert est.confidence == pytest.approx(0.5, abs=1e-6)


def test_prediction_integrates_velocity_in_world_frame():
    est = PoseEstimator()
    est.reset(np.array([0.0, 0.0, np.pi / 2]))
    tel = RawTelemetry(stamp_ns=0, vel_body=np.array([1.0, 0.0, 0.0]), omega_body=np.zeros(3))
    p = est.predict(tel, 1.0)
    # Facing +y, moving forward 1 m along body x -> world +y.
    assert p[0] == pytest.approx(0.0, abs=1e-9)
    assert p[1] == pytest.approx(1.0, abs=1e-9)


def test_rejected_icp_does_not_move_the_pose():
    m = make_map()
    icp = MapICP()
    icp.set_map(m)
    est = PoseEstimator(PoseEstimatorConfig(map_icp_enabled=True), icp)
    est.reset(np.zeros(3))
    before = est._pose.copy()

    bad = np.column_stack([np.random.default_rng(9).uniform(20, 21, (100, 2)), np.zeros(100)])
    out = est.correct(bad)
    assert not out.valid or out.source == "dead_reckoning"
    assert np.allclose(est._pose, before), "a rejected fix must not be applied"


def test_repeated_icp_failures_invalidate_the_pose():
    m = make_map()
    icp = MapICP()
    icp.set_map(m)
    est = PoseEstimator(PoseEstimatorConfig(map_icp_enabled=True), icp)
    est.reset(np.zeros(3))
    bad = np.column_stack([np.random.default_rng(9).uniform(20, 21, (100, 2)), np.zeros(100)])
    out = None
    for _ in range(3):
        out = est.correct(bad)
    assert out is not None and not out.valid
