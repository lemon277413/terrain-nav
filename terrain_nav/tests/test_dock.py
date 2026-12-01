"""Unit tests for the docking state machine (plan v3 §12.2)."""

from __future__ import annotations

import numpy as np
import pytest

from terrain_nav.core.mission.dock import DockConfig, DockState, Docking

GOAL = np.array([2.0, 0.0])
HEADING = 0.0


def make(goal=GOAL, heading=HEADING, **kw) -> Docking:
    return Docking(np.asarray(goal, float), heading, DockConfig(**kw))


def pose(x, y, yaw=0.0) -> np.ndarray:
    return np.array([x, y, yaw], float)


def run_until(d: Docking, p: np.ndarray, state: DockState, dt: float = 0.1, max_steps: int = 500):
    for _ in range(max_steps):
        out = d.update(p, dt)
        if out.state is state:
            return out
    raise AssertionError(f"never reached {state}, stuck at {d.state}")


# --------------------------------------------------------------------------- #
# transitions
# --------------------------------------------------------------------------- #


def test_far_away_delegates_to_navigation():
    d = make()
    out = d.update(pose(0.0, 0.0), 0.1)
    assert out.state is DockState.APPROACH
    assert out.note == "delegate to navigation"
    assert out.vx == 0.0 and out.wz == 0.0


def test_enters_align_within_approach_distance():
    d = make()
    d.update(pose(1.5, 0.0), 0.1)  # 0.5 m away
    out = d.update(pose(1.5, 0.0), 0.1)
    assert out.state in (DockState.ALIGN, DockState.SETTLE)


def test_align_rotates_toward_goal_heading():
    d = make()
    d.update(pose(1.5, 0.0, yaw=0.5), 0.1)
    out = d.update(pose(1.5, 0.0, yaw=0.5), 0.1)
    assert out.state is DockState.ALIGN
    assert out.wz < 0, "must rotate to reduce the positive heading error"


def test_align_completes_and_moves_to_settle():
    d = make()
    d._enter(DockState.ALIGN)
    out = d.update(pose(1.5, 0.0, yaw=0.01), 0.1)
    assert out.state is DockState.SETTLE


def test_settle_creeps_forward():
    d = make()
    d._enter(DockState.SETTLE)
    out = d.update(pose(1.9, 0.0), 0.1)
    assert out.state is DockState.SETTLE
    assert out.vx == pytest.approx(DockConfig().settle_speed)


def test_reaches_hold_then_done():
    d = make()
    d._enter(DockState.SETTLE)
    out = d.update(pose(1.95, 0.0), 0.1)  # within 0.10 m? no -> creep
    d._enter(DockState.SETTLE)
    out = d.update(pose(2.0, 0.0), 0.1)
    assert out.state is DockState.HOLD

    done = False
    for _ in range(40):
        out = d.update(pose(2.0, 0.0), 0.1)
        if out.done:
            done = True
            break
    assert done
    assert out.state is DockState.DONE


def test_hold_requires_full_duration():
    d = make()
    d._enter(DockState.SETTLE)
    d.update(pose(2.0, 0.0), 0.1)
    assert d.state is DockState.HOLD
    out = d.update(pose(2.0, 0.0), 0.1)
    assert not out.done, "one tick is not a stable stop"
    assert out.vx == 0.0 and out.wz == 0.0


def test_drift_during_hold_triggers_resettle():
    d = make()
    d._enter(DockState.SETTLE)
    d.update(pose(2.0, 0.0), 0.1)
    assert d.state is DockState.HOLD
    out = d.update(pose(2.2, 0.0), 0.1)  # 0.2 m drift > 0.05 m
    assert out.state is DockState.SETTLE
    assert "drift" in out.note


def test_repeated_drift_aborts():
    d = make()
    d._enter(DockState.SETTLE)
    d.update(pose(2.0, 0.0), 0.1)
    for _ in range(3):
        d._enter(DockState.HOLD)
        out = d.update(pose(2.5, 0.0), 0.1)
    assert out.state is DockState.ABORT
    assert out.aborted


def test_timeout_aborts():
    d = make(timeout_align_s=0.5)
    d._enter(DockState.ALIGN)
    out = None
    for _ in range(20):
        out = d.update(pose(1.5, 0.0, yaw=1.0), 0.1)
    assert out is not None and out.aborted


def test_no_heading_constraint_skips_align():
    d = make(heading=None)
    d._enter(DockState.ALIGN)
    out = d.update(pose(1.5, 0.0), 0.1)
    assert out.state is DockState.SETTLE


def test_terminal_states_are_idempotent():
    d = make()
    d._enter(DockState.DONE)
    a = d.update(pose(2.0, 0.0), 0.1)
    b = d.update(pose(2.0, 0.0), 0.1)
    assert a.done and b.done
