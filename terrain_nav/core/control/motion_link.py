"""MotionLink -- the single owner of motion commands.

Facts that shape this design (plan v3 §11):

* ``velocity_sequence`` is an open-loop, fixed-duration call. The robot executes
  the whole segment. Nothing on the robot honours our TTL.
* Therefore the segment duration ``dur`` is the only real safety parameter: worst
  case extra travel = ``v * dur``. TTL only decides whether we *issue* a segment.
* While the call is in flight we cannot send anything. A stop request is latched
  in ``_pending_stop`` and issued the instant the call returns.
* ``passive()`` makes the robot limp and fall. It is never a stop.
* ``emergency()`` is a human-supervised action and is never simulated in software.

Only ``MotionLink`` may call the SDK motion API. Everything else submits to the
command slot.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Protocol

import numpy as np

from terrain_nav.core.types import CommandExecutionStatus, VelocityCommand


class RobotMotionClient(Protocol):
    def velocity_sequence(self, steps, *, gait: str, speed_ratio: int, stand_down_after: bool) -> None: ...
    def balance_stand(self) -> None: ...
    def ready(self) -> None: ...


class StopMode(IntEnum):
    RUN = 0
    SAFE = 1  # zero segments then balance_stand
    EMERGENCY = 2  # send nothing; wait for a human


class CommandSlot:
    """Length-one mailbox: the newest command always wins, older ones are dropped."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._cmd: VelocityCommand | None = None
        self.dropped = 0

    def put(self, cmd: VelocityCommand) -> None:
        with self._lock:
            if self._cmd is not None:
                self.dropped += 1
            self._cmd = cmd

    def take(self) -> VelocityCommand | None:
        with self._lock:
            cmd, self._cmd = self._cmd, None
            return cmd

    def peek(self) -> VelocityCommand | None:
        with self._lock:
            return self._cmd


@dataclass
class MotionLinkConfig:
    segment_s: float = 0.20  # worst-case unstoppable travel = v * segment_s
    rate_hz: float = 5.0
    gait: str = "walk"
    speed_ratio: int = 60
    zero_retries: int = 2
    safe_stop_segments: int = 3


class MotionLink:
    def __init__(self, client: RobotMotionClient, cfg: MotionLinkConfig | None = None) -> None:
        self.client = client
        self.cfg = cfg or MotionLinkConfig()
        self.slot = CommandSlot()
        self._stop_mode = StopMode.RUN
        self._pending_stop = False
        self._safe_stop_count = 0
        self._status: dict[int, CommandExecutionStatus] = {}
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None
        self._running = False
        self._sender_thread_id: int | None = None
        self.calls: list[tuple[float, float, float, float]] = []

    # -- submission --------------------------------------------------------- #

    def submit(self, cmd: VelocityCommand) -> None:
        if self._stop_mode != StopMode.RUN:
            return
        self.slot.put(cmd)

    def request_stop(self) -> None:
        """Normal stop: issue a zero segment as soon as possible."""
        self._pending_stop = True

    def request_safe_stop(self) -> None:
        self._stop_mode = StopMode.SAFE
        self._safe_stop_count = 0
        self._pending_stop = True

    def request_emergency(self) -> None:
        self._stop_mode = StopMode.EMERGENCY
        self._pending_stop = False

    def reset_emergency(self, *, operator_confirmed: bool = False) -> None:
        if not operator_confirmed:
            raise RuntimeError("emergency reset requires explicit operator confirmation")
        self._stop_mode = StopMode.RUN
        self._safe_stop_count = 0

    @property
    def stop_mode(self) -> StopMode:
        return self._stop_mode

    # -- status ------------------------------------------------------------- #

    def status(self, command_id: int) -> CommandExecutionStatus | None:
        return self._status.get(command_id)

    def _record(self, st: CommandExecutionStatus) -> None:
        self._status[st.command_id] = st
        if len(self._status) > 256:
            oldest = min(self._status)
            self._status.pop(oldest, None)

    # -- one iteration ------------------------------------------------------ #

    def step_once(self, now_ns: int | None = None) -> CommandExecutionStatus | None:
        now = int(now_ns if now_ns is not None else time.monotonic_ns())
        self._sender_thread_id = threading.get_ident()

        if self._stop_mode == StopMode.EMERGENCY:
            self.slot.take()
            return None

        if self._stop_mode == StopMode.SAFE:
            return self._do_safe_stop(now)

        if self._pending_stop:
            self._pending_stop = False
            self.slot.take()
            return self._send_zero(now, command_id=-1, note="pending_stop")

        cmd = self.slot.take()
        if cmd is None:
            return None

        age_ms = (now - cmd.stamp_ns) / 1e6
        if age_ms > cmd.ttl_ms:
            return self._send_zero(now, command_id=cmd.command_id, note=f"ttl {age_ms:.0f}ms")

        return self._send_segment(now, cmd)

    def _send_segment(self, now: int, cmd: VelocityCommand) -> CommandExecutionStatus:
        st = CommandExecutionStatus(
            command_id=cmd.command_id,
            submitted_ns=cmd.stamp_ns,
            accepted=False,
            requested_duration_s=self.cfg.segment_s,
        )
        try:
            t0 = time.monotonic_ns()
            st.started_ns = t0
            self.client.velocity_sequence(
                [(float(cmd.vx), float(cmd.vy), float(cmd.wz), self.cfg.segment_s)],
                gait=self.cfg.gait,
                speed_ratio=self.cfg.speed_ratio,
                stand_down_after=False,  # never lie down between segments
            )
            st.finished_ns = time.monotonic_ns()
            st.actual_duration_s = (st.finished_ns - t0) / 1e9
            st.accepted = True
            st.outcome = "completed"
            self.calls.append((cmd.vx, cmd.vy, cmd.wz, self.cfg.segment_s))
        except Exception as exc:  # noqa: BLE001 - the SDK raises arbitrary types
            st.outcome = "rejected"
            st.note = f"{type(exc).__name__}: {exc}"
            self.request_safe_stop()
        self._record(st)
        return st

    def _send_zero(self, now: int, *, command_id: int, note: str) -> CommandExecutionStatus:
        st = CommandExecutionStatus(
            command_id=command_id,
            submitted_ns=now,
            requested_duration_s=self.cfg.segment_s,
        )
        try:
            self.client.velocity_sequence(
                [(0.0, 0.0, 0.0, self.cfg.segment_s)],
                gait=self.cfg.gait,
                speed_ratio=self.cfg.speed_ratio,
                stand_down_after=False,
            )
            st.accepted = True
            st.outcome = "completed"
            self.calls.append((0.0, 0.0, 0.0, self.cfg.segment_s))
        except Exception as exc:  # noqa: BLE001
            st.outcome = "rejected"
            st.note = f"{type(exc).__name__}: {exc}"
        st.note = note
        if command_id >= 0:
            self._record(st)
        return st

    def _do_safe_stop(self, now: int) -> CommandExecutionStatus | None:
        if self._safe_stop_count < self.cfg.safe_stop_segments:
            self._safe_stop_count += 1
            return self._send_zero(
                now, command_id=-1, note=f"safe_stop {self._safe_stop_count}/{self.cfg.safe_stop_segments}"
            )
        if self._safe_stop_count == self.cfg.safe_stop_segments:
            self._safe_stop_count += 1
            try:
                self.client.balance_stand()
            except Exception:  # noqa: BLE001
                pass
            return CommandExecutionStatus(
                command_id=-1, submitted_ns=now, accepted=True, outcome="completed", note="balance_stand"
            )
        return None

    # -- thread ------------------------------------------------------------- #

    def start(self) -> None:
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="motion-link", daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        period = 1.0 / max(self.cfg.rate_hz, 1e-3)
        while self._running:
            t0 = time.monotonic()
            try:
                self.step_once()
            except Exception:  # noqa: BLE001 - never let the sender die silently
                self.request_safe_stop()
            dt = time.monotonic() - t0
            if dt < period:
                time.sleep(period - dt)

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
