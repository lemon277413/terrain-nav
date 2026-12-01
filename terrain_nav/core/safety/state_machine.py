"""Safety finite state machine.

The critical change from the plan's earlier drafts (P0-5): MAP_BUILD has NO
timeout exit. Leaving MAP_BUILD requires all four conditions to hold
simultaneously:

    1. a fully known-free path to the next gate exists,
    2. every cell on it satisfies the braking constraint,
    3. the robot's full footprint is collision-free at the current pose,
    4. the pose is valid with confidence above the threshold.

If not, the machine explores (``EXPLORATION``) or stops (``STOP_SAFE``). It never
"gives up and goes anyway".

``E_STOP`` is latched and only an explicit operator reset leaves it.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class State(str, Enum):
    BOOT = "boot"
    CALIBRATE = "calibrate"
    STAND = "stand"
    MAP_BUILD = "map_build"
    NAVIGATE = "navigate"
    DEGRADED = "degraded"
    REPLAN = "replan"
    EXPLORATION = "exploration"
    DOCK = "dock"
    DONE = "done"
    STOP_SAFE = "stop_safe"
    E_STOP = "e_stop"


@dataclass(frozen=True)
class Thresholds:
    depth_stale_s: float = 0.200
    lidar_stale_s: float = 0.300
    pose_stale_s: float = 0.200
    imu_stale_s: float = 0.050
    degraded_to_stop_s: float = 1.5
    unknown_ratio_degraded: float = 0.40
    unknown_ratio_stop: float = 0.70
    cross_track_degraded: float = 0.40
    rollover_deg: float = 30.0
    battery_min: float = 15.0
    pose_confidence_min: float = 0.5
    max_replan_failures: int = 3
    # MAP_BUILD must be allowed to accumulate observations: every cell needs
    # min_hits (2) frames before it is known. Giving up after a handful of
    # ticks guaranteed failure on the very first plan.
    max_build_attempts: int = 100


@dataclass
class Health:
    depth_age_s: float = 0.0
    lidar_age_s: float = 0.0
    pose_age_s: float = 0.0
    imu_age_s: float = 0.0
    pose_valid: bool = True
    pose_confidence: float = 1.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    battery_pct: float = 100.0
    sdk_fault: bool = False

    free_path_available: bool = False
    braking_ok: bool = False
    footprint_clear: bool = True
    frontier_available: bool = False
    unknown_ratio_ahead: float = 0.0
    cross_track: float = 0.0
    replan_failures: int = 0


class SafetyFSM:
    def __init__(self, thresholds: Thresholds | None = None) -> None:
        self.t = thresholds or Thresholds()
        self.state = State.BOOT
        self._degraded_timer = 0.0
        self._build_attempts = 0

    # ------------------------------------------------------------------ #

    def _sensor_stale(self, h: Health) -> bool:
        t = self.t
        return (
            h.depth_age_s > t.depth_stale_s
            or h.lidar_age_s > t.lidar_stale_s
            or h.pose_age_s > t.pose_stale_s
            or h.imu_age_s > t.imu_stale_s
            or not h.pose_valid
        )

    def _rollover(self, h: Health) -> bool:
        return abs(h.roll_deg) > self.t.rollover_deg or abs(h.pitch_deg) > self.t.rollover_deg

    def map_build_ready(self, h: Health) -> bool:
        """All four MAP_BUILD exit conditions. No timeout clause exists."""
        return (
            h.free_path_available
            and h.braking_ok
            and h.footprint_clear
            and h.pose_valid
            and h.pose_confidence >= self.t.pose_confidence_min
        )

    # ------------------------------------------------------------------ #

    def update(self, h: Health, dt: float) -> State:
        if self.state is State.E_STOP:
            return self.state

        # -- hard stop conditions -------------------------------------- #
        if (
            self._rollover(h)
            or h.sdk_fault
            or h.battery_pct < self.t.battery_min
        ):
            self.state = State.E_STOP
            return self.state

        if h.unknown_ratio_ahead > self.t.unknown_ratio_stop:
            self.state = State.STOP_SAFE
            return self.state

        if h.replan_failures >= self.t.max_replan_failures:
            self.state = State.STOP_SAFE
            return self.state

        # -- degraded --------------------------------------------------- #
        degraded = (
            self._sensor_stale(h)
            or h.unknown_ratio_ahead > self.t.unknown_ratio_degraded
            or h.cross_track > self.t.cross_track_degraded
        )
        if degraded and self.state not in (State.DEGRADED, State.STOP_SAFE):
            self.state = State.DEGRADED
            self._degraded_timer = 0.0
            return self.state
        if self.state is State.DEGRADED:
            if degraded:
                self._degraded_timer += dt
                if self._degraded_timer > self.t.degraded_to_stop_s:
                    self.state = State.STOP_SAFE
                return self.state
            self.state = State.NAVIGATE
            return self.state

        # -- boot sequence ---------------------------------------------- #
        if self.state is State.BOOT:
            self.state = State.CALIBRATE
            return self.state
        if self.state is State.CALIBRATE:
            self.state = State.STAND
            return self.state
        if self.state is State.STAND:
            self.state = State.MAP_BUILD
            return self.state

        if self.state is State.MAP_BUILD:
            if self.map_build_ready(h):
                self._build_attempts = 0
                self.state = State.NAVIGATE
            elif h.frontier_available:
                self.state = State.EXPLORATION
            else:
                self._build_attempts += 1
                if self._build_attempts > self.t.max_build_attempts:
                    self.state = State.STOP_SAFE
            return self.state

        if self.state is State.EXPLORATION:
            if self.map_build_ready(h):
                self._build_attempts = 0
                self.state = State.NAVIGATE
            elif not h.frontier_available:
                self._build_attempts += 1
                if self._build_attempts > self.t.max_build_attempts:
                    self.state = State.STOP_SAFE
            return self.state

        if self.state is State.NAVIGATE:
            if h.cross_track > self.t.cross_track_degraded:
                self.state = State.REPLAN
            return self.state

        if self.state is State.REPLAN:
            if h.free_path_available:
                self.state = State.NAVIGATE
            return self.state

        return self.state

    # ------------------------------------------------------------------ #

    def operator_reset(self, *, confirmed: bool = False) -> None:
        if not confirmed:
            raise RuntimeError("E_STOP reset requires explicit operator confirmation")
        if self.state is State.E_STOP:
            self.state = State.STOP_SAFE
        self._degraded_timer = 0.0
        self._build_attempts = 0

    def reset_to_boot(self, *, confirmed: bool = False) -> None:
        if not confirmed:
            raise RuntimeError("a full reset requires explicit operator confirmation")
        self.state = State.BOOT
        self._degraded_timer = 0.0
        self._build_attempts = 0
