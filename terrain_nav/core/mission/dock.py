"""Docking state machine for the goal area (plan v3 §12.2).

    APPROACH -> ALIGN -> SETTLE -> HOLD -> DONE
         ^        |         |        |
         +------ ABORT <------+--------+

The competition scores "stable stop in the target area", so this is modelled
explicitly rather than being the tail end of path following.

Pure decision logic: it consumes a pose and returns an intent. No SDK calls, no
threads -- so it can be tested at 1 kHz without a robot.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

import numpy as np


class DockState(str, Enum):
    APPROACH = "approach"
    ALIGN = "align"
    SETTLE = "settle"
    HOLD = "hold"
    DONE = "done"
    ABORT = "abort"


@dataclass(frozen=True)
class DockConfig:
    approach_distance: float = 0.6  # m, hand over from navigation here
    align_tol_rad: float = float(np.deg2rad(10.0))
    yaw_gain: float = 1.5  # rad/s per rad
    max_wz: float = 0.5  # rad/s
    settle_speed: float = 0.10  # m/s
    settle_pos_tol: float = 0.10  # m
    hold_s: float = 3.0
    hold_drift_tol: float = 0.05  # m
    hold_settle_speed: float = 0.05

    timeout_approach_s: float = 60.0
    timeout_align_s: float = 10.0
    timeout_settle_s: float = 15.0


@dataclass
class DockOutput:
    state: DockState
    vx: float = 0.0
    wz: float = 0.0
    done: bool = False
    aborted: bool = False
    note: str = ""


def _wrap(a: float) -> float:
    return float((a + np.pi) % (2 * np.pi) - np.pi)


class Docking:
    def __init__(
        self,
        goal_xy: np.ndarray,
        goal_heading: float | None,
        cfg: DockConfig | None = None,
    ) -> None:
        self.goal = np.asarray(goal_xy, float)[:2]
        self.goal_heading = goal_heading
        self.cfg = cfg or DockConfig()
        self.state = DockState.APPROACH
        self._t_state = 0.0
        self._t_hold = 0.0
        self._hold_anchor: np.ndarray | None = None
        self._abort_attempts = 0

    # ------------------------------------------------------------------ #

    def _enter(self, state: DockState) -> None:
        self.state = state
        self._t_state = 0.0

    def _timeout(self) -> bool:
        c = self.cfg
        limit = {
            DockState.APPROACH: c.timeout_approach_s,
            DockState.ALIGN: c.timeout_align_s,
            DockState.SETTLE: c.timeout_settle_s,
            DockState.HOLD: c.hold_s * 2.0,
        }.get(self.state)
        return limit is not None and self._t_state > limit

    def update(self, pose_xyyaw: np.ndarray, dt: float) -> DockOutput:
        pose = np.asarray(pose_xyyaw, float)
        xy = pose[:2]
        yaw = float(pose[2]) if len(pose) > 2 else 0.0
        dist = float(np.linalg.norm(self.goal - xy))
        self._t_state += dt

        if self.state in (DockState.DONE, DockState.ABORT):
            return DockOutput(self.state, done=self.state is DockState.DONE, aborted=self.state is DockState.ABORT)

        if self._timeout():
            self._enter(DockState.ABORT)
            return DockOutput(self.state, aborted=True, note="timeout")

        if self.state is DockState.APPROACH:
            if dist <= self.cfg.approach_distance:
                self._enter(DockState.ALIGN)
            else:
                return DockOutput(self.state, vx=0.0, note="delegate to navigation")

        if self.state is DockState.ALIGN:
            if self.goal_heading is None:
                self._enter(DockState.SETTLE)
            else:
                err = _wrap(self.goal_heading - yaw)
                if abs(err) <= self.cfg.align_tol_rad:
                    self._enter(DockState.SETTLE)
                else:
                    wz = float(np.clip(self.cfg.yaw_gain * err, -self.cfg.max_wz, self.cfg.max_wz))
                    return DockOutput(self.state, wz=wz)

        if self.state is DockState.SETTLE:
            if dist <= self.cfg.settle_pos_tol:
                self._enter(DockState.HOLD)
                self._hold_anchor = xy.copy()
                self._t_hold = 0.0
            else:
                # Creep straight at the goal; the heading is already aligned.
                err = _wrap(np.arctan2(self.goal[1] - xy[1], self.goal[0] - xy[0]) - yaw)
                wz = float(np.clip(self.cfg.yaw_gain * err, -self.cfg.max_wz, self.cfg.max_wz))
                return DockOutput(self.state, vx=self.cfg.settle_speed, wz=wz)

        if self.state is DockState.HOLD:
            assert self._hold_anchor is not None
            drift = float(np.linalg.norm(xy - self._hold_anchor))
            if drift > self.cfg.hold_drift_tol:
                # Drifted out of the box: try to settle once more.
                self._abort_attempts += 1
                if self._abort_attempts > 2:
                    self._enter(DockState.ABORT)
                    return DockOutput(self.state, aborted=True, note="drift")
                self._enter(DockState.SETTLE)
                return DockOutput(self.state, note="drift, re-settling")

            self._t_hold += dt
            if self._t_hold >= self.cfg.hold_s:
                self._enter(DockState.DONE)
                return DockOutput(self.state, done=True, note="stable")
            return DockOutput(self.state, vx=0.0, wz=0.0)

        return DockOutput(self.state)
