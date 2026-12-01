"""Unit tests for MotionLink: single sender, latch, stop levels, TTL semantics."""

from __future__ import annotations

import threading
import time

import pytest

from terrain_nav.core.control.motion_link import (
    CommandSlot,
    MotionLink,
    MotionLinkConfig,
    StopMode,
)
from terrain_nav.core.types import VelocityCommand


class FakeClient:
    def __init__(self) -> None:
        self.calls: list[tuple] = []
        self.threads: set[int] = set()
        self.stand_calls = 0
        self.raise_on_send = False

    def velocity_sequence(self, steps, *, gait, speed_ratio, stand_down_after):
        self.threads.add(threading.get_ident())
        if self.raise_on_send:
            raise RuntimeError("boom")
        self.calls.append((tuple(steps), gait, speed_ratio, stand_down_after))

    def balance_stand(self):
        self.stand_calls += 1

    def ready(self):
        pass


def cmd(cid: int, vx: float, stamp_ns: int, ttl_ms: int = 100) -> VelocityCommand:
    return VelocityCommand(stamp_ns=stamp_ns, command_id=cid, vx=vx, ttl_ms=ttl_ms)


# --------------------------------------------------------------------------- #
# slot
# --------------------------------------------------------------------------- #


def test_slot_latest_wins_and_counts_drops():
    slot = CommandSlot()
    slot.put(cmd(1, 0.1, 0))
    slot.put(cmd(2, 0.2, 0))
    got = slot.take()
    assert got is not None and got.command_id == 2
    assert slot.dropped == 1
    assert slot.take() is None


# --------------------------------------------------------------------------- #
# send semantics
# --------------------------------------------------------------------------- #


def test_sends_latest_command_only():
    fake = FakeClient()
    link = MotionLink(fake, MotionLinkConfig(segment_s=0.2))
    now = time.monotonic_ns()
    link.submit(cmd(1, 0.1, now))
    link.submit(cmd(2, 0.3, now))
    link.step_once(now)
    assert len(fake.calls) == 1
    steps, _, _, _ = fake.calls[0]
    assert steps[0][0] == pytest.approx(0.3)


def test_stand_down_after_is_always_false():
    fake = FakeClient()
    link = MotionLink(fake)
    now = time.monotonic_ns()
    link.submit(cmd(1, 0.2, now))
    link.step_once(now)
    assert fake.calls[0][3] is False


def test_stale_command_is_not_sent():
    fake = FakeClient()
    link = MotionLink(fake)
    now = time.monotonic_ns()
    link.submit(cmd(1, 0.5, now - 500_000_000, ttl_ms=100))  # 500 ms old
    st = link.step_once(now)
    assert st is not None
    assert st.command_id == 1
    assert st.note.startswith("ttl")
    # A zero segment must have been issued instead of the stale motion.
    assert fake.calls[0][0][0][0] == 0.0


def test_no_command_no_call():
    fake = FakeClient()
    link = MotionLink(fake)
    assert link.step_once(time.monotonic_ns()) is None
    assert fake.calls == []


# --------------------------------------------------------------------------- #
# stop levels
# --------------------------------------------------------------------------- #


def test_pending_stop_issues_zero_before_next_command():
    fake = FakeClient()
    link = MotionLink(fake)
    now = time.monotonic_ns()
    link.request_stop()
    link.submit(cmd(1, 0.9, now))  # submitted after the stop request
    link.step_once(now)
    steps = fake.calls[0][0]
    assert steps[0][0] == 0.0, "stop must win over a queued motion command"


def test_exception_triggers_safe_stop():
    fake = FakeClient()
    fake.raise_on_send = True
    link = MotionLink(fake)
    now = time.monotonic_ns()
    link.submit(cmd(1, 0.2, now))
    st = link.step_once(now)
    assert st is not None and st.outcome == "rejected"
    assert link.stop_mode == StopMode.SAFE


def test_safe_stop_sequence():
    fake = FakeClient()
    link = MotionLink(fake, MotionLinkConfig(safe_stop_segments=3))
    now = time.monotonic_ns()
    link.request_safe_stop()
    for _ in range(3):
        link.step_once(now)
    assert len(fake.calls) == 3
    assert all(c[0][0][0] == 0.0 for c in fake.calls)
    link.step_once(now)  # triggers balance_stand
    assert fake.stand_calls == 1
    link.step_once(now)
    assert fake.stand_calls == 1, "balance_stand must only be called once"


def test_submit_ignored_after_safe_stop():
    fake = FakeClient()
    link = MotionLink(fake)
    link.request_safe_stop()
    link.submit(cmd(1, 0.9, time.monotonic_ns()))
    assert link.slot.peek() is None


def test_emergency_sends_nothing_and_ignores_submit():
    fake = FakeClient()
    link = MotionLink(fake)
    link.request_emergency()
    link.submit(cmd(1, 0.9, time.monotonic_ns()))
    assert link.step_once(time.monotonic_ns()) is None
    assert fake.calls == []


def test_emergency_reset_requires_operator_confirmation():
    link = MotionLink(FakeClient())
    link.request_emergency()
    with pytest.raises(RuntimeError):
        link.reset_emergency()
    link.reset_emergency(operator_confirmed=True)
    assert link.stop_mode == StopMode.RUN


# --------------------------------------------------------------------------- #
# single sender
# --------------------------------------------------------------------------- #


def test_all_calls_come_from_one_thread():
    fake = FakeClient()
    link = MotionLink(fake, MotionLinkConfig(segment_s=0.01, rate_hz=200))
    link.start()

    def producer(base: float) -> None:
        for i in range(20):
            link.submit(cmd(int(base * 100) + i, 0.1 + base, time.monotonic_ns()))
            time.sleep(0.001)

    threads = [threading.Thread(target=producer, args=(k,)) for k in range(4)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    time.sleep(0.1)
    link.stop()

    assert len(fake.threads) == 1, "the SDK must be called from exactly one thread"
    assert len(fake.calls) > 0
