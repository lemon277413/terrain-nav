"""Unit tests for the speed profile (plan v3 §10.1)."""

from __future__ import annotations

import numpy as np
import pytest

from terrain_nav.core.planning.speed_profile import (
    SpeedParams,
    apply_accel_limits,
    compose,
    d_brake,
    v_cap,
    v_curvature,
    v_safety,
    v_terrain,
)

P = SpeedParams()


def test_v_curvature_decreases_with_curvature():
    k = np.array([0.0, 0.1, 0.5, 1.0, 2.0])
    v = v_curvature(k, P)
    assert np.all(np.diff(v) < 0)
    assert v[0] == pytest.approx(np.sqrt(P.a_lat_max / 1e-3), rel=1e-6)


def test_v_terrain_is_vref_on_flat():
    v = v_terrain(np.zeros(1), np.zeros(1), np.zeros(1), P)
    assert v[0] == pytest.approx(P.v_ref)


def test_v_terrain_decreases_with_slope_and_step():
    flat = v_terrain(np.array([0.0]), np.array([0.0]), np.array([0.0]), P)[0]
    slope = v_terrain(np.array([15.0]), np.array([0.0]), np.array([0.0]), P)[0]
    step = v_terrain(np.array([0.0]), np.array([0.10]), np.array([0.0]), P)[0]
    assert slope < flat
    assert step < flat
    assert step < slope


def test_v_cap_takes_the_minimum():
    v = v_cap(
        near_obstacle=np.array([False, True]),
        on_slope=np.array([False, False]),
        on_step=np.array([True, False]),
        unknown=np.array([False, False]),
        crouch=np.array([False, False]),
        p=P,
    )
    assert v[0] == pytest.approx(P.v_cap_step)
    assert v[1] == pytest.approx(P.v_cap_near_obstacle)


def test_v_cap_crouch_is_most_restrictive():
    v = v_cap(
        near_obstacle=np.array([True]),
        on_slope=np.array([True]),
        on_step=np.array([True]),
        unknown=np.array([True]),
        crouch=np.array([True]),
        p=P,
    )
    assert v[0] == pytest.approx(min(
        P.v_cap_near_obstacle, P.v_cap_slope, P.v_cap_step, P.v_cap_unknown, P.v_cap_crouch
    ))


def test_d_brake_monotone_and_includes_latency():
    v = np.array([0.0, 0.5, 1.0])
    d = d_brake(v, P)
    assert np.all(np.diff(d) > 0)
    assert d[0] == pytest.approx(P.d_margin)


def test_v_safety_is_zero_when_free_run_is_short():
    assert v_safety(np.array([0.1]), P)[0] == 0.0


def test_v_safety_round_trips_through_d_brake():
    d = np.array([2.0, 3.0])
    v = v_safety(d, P)
    assert np.all(d_brake(v, P) <= d + 1e-9)


def test_compose_zeroes_below_threshold():
    n = 4
    v = compose(
        np.full(n, 0.05),
        np.full(n, 0.05),
        np.full(n, 0.05),
        np.full(n, 0.05),
        P,
    )
    assert np.all(v == 0.0), "must stop, not creep at 0.12 m/s"


def test_compose_never_raises_a_safety_cap():
    n = 3
    v_curv = np.array([1.0, 1.0, 1.0])
    v_terr = np.array([1.0, 1.0, 1.0])
    v_c = np.array([1.0, 1.0, 1.0])
    v_safe = np.array([0.05, 0.20, 0.50])
    out = compose(v_curv, v_terr, v_c, v_safe, P)
    assert out[0] == 0.0
    assert out[1] == pytest.approx(0.20)
    assert out[2] == pytest.approx(0.50)


def test_compose_lethal_forces_zero():
    n = 2
    ones = np.ones(n)
    out = compose(ones, ones, ones, ones, P, lethal=np.array([True, False]))
    assert out[0] == 0.0 and out[1] > 0


def test_compose_safety_stop_forces_zero():
    ones = np.ones(2)
    out = compose(ones, ones, ones, ones, P, safety_stop=True)
    assert np.all(out == 0.0)


def test_accel_limits_respected():
    v = np.array([1.0, 1.0, 1.0, 1.0, 0.0])
    ds = np.full(5, 0.1)
    out = apply_accel_limits(v, ds, P)
    # decelerating into a stop must ramp down, not jump
    assert np.all(np.diff(out[:4]) <= 1e-9)
    assert out[4] == 0.0
    for i in range(1, len(out)):
        max_v = np.sqrt(out[i - 1] ** 2 + 2 * P.a_acc * ds[i])
        assert out[i] <= max_v + 1e-9
