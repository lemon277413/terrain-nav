"""Unit tests for the safety FSM, especially the MAP_BUILD exit conditions."""

from __future__ import annotations

import pytest

from terrain_nav.core.safety.state_machine import Health, SafetyFSM, State, Thresholds


def ready_health(**kw) -> Health:
    base = dict(
        free_path_available=True,
        braking_ok=True,
        footprint_clear=True,
        pose_valid=True,
        pose_confidence=0.9,
    )
    base.update(kw)
    return Health(**base)


def drive_to(fsm: SafetyFSM, state: State, h: Health, dt: float = 0.1) -> None:
    for _ in range(20):
        fsm.update(h, dt)
        if fsm.state is state:
            return
    raise AssertionError(f"never reached {state}; at {fsm.state}")


# --------------------------------------------------------------------------- #
# P0-5: no timeout escape from MAP_BUILD
# --------------------------------------------------------------------------- #


def test_map_build_does_not_exit_on_time_alone():
    fsm = SafetyFSM()
    drive_to(fsm, State.MAP_BUILD, Health(), dt=0.1)
    bad = Health(free_path_available=False, frontier_available=False)
    for _ in range(1000):  # 100 s of doing nothing useful
        fsm.update(bad, 0.1)
    assert fsm.state is not State.NAVIGATE, "MAP_BUILD must never be bypassed by a timer"


def test_map_build_requires_all_four_conditions():
    fsm = SafetyFSM()
    drive_to(fsm, State.MAP_BUILD, Health())

    for missing in ("free_path_available", "braking_ok", "footprint_clear", "pose_valid"):
        h = ready_health(**{missing: False})
        fsm2 = SafetyFSM()
        drive_to(fsm2, State.MAP_BUILD, Health())
        fsm2.update(h, 0.1)
        assert fsm2.state is not State.NAVIGATE, f"{missing} alone must block entry"

    low_conf = ready_health(pose_confidence=0.2)
    fsm3 = SafetyFSM()
    drive_to(fsm3, State.MAP_BUILD, Health())
    fsm3.update(low_conf, 0.1)
    assert fsm3.state is not State.NAVIGATE


def test_map_build_exits_when_all_conditions_hold():
    fsm = SafetyFSM()
    drive_to(fsm, State.MAP_BUILD, Health())
    fsm.update(ready_health(), 0.1)
    assert fsm.state is State.NAVIGATE


def test_map_build_explores_when_frontier_exists():
    fsm = SafetyFSM()
    drive_to(fsm, State.MAP_BUILD, Health())
    h = Health(free_path_available=False, frontier_available=True)
    fsm.update(h, 0.1)
    assert fsm.state is State.EXPLORATION


def test_map_build_stops_when_nothing_can_be_done():
    fsm = SafetyFSM(Thresholds(max_build_attempts=2))
    drive_to(fsm, State.MAP_BUILD, Health())
    h = Health(free_path_available=False, frontier_available=False)
    for _ in range(5):
        fsm.update(h, 0.1)
    assert fsm.state is State.STOP_SAFE


# --------------------------------------------------------------------------- #
# degraded
# --------------------------------------------------------------------------- #


def test_stale_depth_enters_degraded():
    fsm = SafetyFSM()
    drive_to(fsm, State.NAVIGATE, ready_health())
    fsm.update(ready_health(depth_age_s=0.5), 0.1)
    assert fsm.state is State.DEGRADED


def test_degraded_persisting_stops():
    fsm = SafetyFSM()
    drive_to(fsm, State.NAVIGATE, ready_health())
    h = ready_health(depth_age_s=0.5)
    for _ in range(30):
        fsm.update(h, 0.1)
    assert fsm.state is State.STOP_SAFE


def test_degraded_recovers_when_sensors_return():
    fsm = SafetyFSM()
    drive_to(fsm, State.NAVIGATE, ready_health())
    fsm.update(ready_health(depth_age_s=0.5), 0.1)
    assert fsm.state is State.DEGRADED
    fsm.update(ready_health(), 0.1)
    assert fsm.state is State.NAVIGATE


def test_too_much_unknown_ahead_stops_immediately():
    fsm = SafetyFSM()
    drive_to(fsm, State.NAVIGATE, ready_health())
    fsm.update(ready_health(unknown_ratio_ahead=0.8), 0.1)
    assert fsm.state is State.STOP_SAFE


# --------------------------------------------------------------------------- #
# emergency
# --------------------------------------------------------------------------- #


def test_rollover_latches_estop():
    fsm = SafetyFSM()
    drive_to(fsm, State.NAVIGATE, ready_health())
    fsm.update(ready_health(roll_deg=35.0), 0.1)
    assert fsm.state is State.E_STOP
    # Even with perfect health it must stay latched.
    for _ in range(10):
        fsm.update(ready_health(), 0.1)
    assert fsm.state is State.E_STOP


def test_estop_requires_operator_confirmation_to_leave():
    fsm = SafetyFSM()
    drive_to(fsm, State.NAVIGATE, ready_health())
    fsm.update(ready_health(roll_deg=35.0), 0.1)
    with pytest.raises(RuntimeError):
        fsm.operator_reset()
    fsm.operator_reset(confirmed=True)
    assert fsm.state is State.STOP_SAFE


def test_sdk_fault_and_low_battery_are_estop():
    fsm = SafetyFSM()
    drive_to(fsm, State.NAVIGATE, ready_health())
    fsm.update(ready_health(sdk_fault=True), 0.1)
    assert fsm.state is State.E_STOP

    fsm2 = SafetyFSM()
    drive_to(fsm2, State.NAVIGATE, ready_health())
    fsm2.update(ready_health(battery_pct=10.0), 0.1)
    assert fsm2.state is State.E_STOP


# --------------------------------------------------------------------------- #
# replan
# --------------------------------------------------------------------------- #


def test_cross_track_triggers_replan():
    fsm = SafetyFSM()
    drive_to(fsm, State.NAVIGATE, ready_health())
    fsm.update(ready_health(cross_track=0.45), 0.1)
    # The degraded gate fires first at 0.40; either DEGRADED or REPLAN is correct.
    assert fsm.state in (State.REPLAN, State.DEGRADED)
