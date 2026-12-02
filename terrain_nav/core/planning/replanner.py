"""Decides when the current plan must be recomputed.

Reasons to replan (plan v3 §5.4 / §4.4):

* there is no plan,
* the map changed and the 20 Hz refresh cadence elapsed,
* the map changed and blocked the robot-relative path lookahead,
* the periodic timer elapsed,
* a lethal cell appeared on the robot-relative path lookahead,
* the cross-track error exceeded the abort threshold.

A full A* rerun is used rather than D* Lite: the local grid is ~26k cells and a
replan costs milliseconds, so incremental bookkeeping buys nothing.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from terrain_nav.core.types import PathPlan


@dataclass(frozen=True)
class ReplanConfig:
    period_s: float = 1.0
    map_change_period_s: float = 0.05  # match the follower's documented 20 Hz cadence
    lookahead_cells: int = 30  # 30 cells = 1.5 m at 0.05 m
    cross_track_abort_m: float = 0.40


@dataclass
class ReplanDecision:
    needed: bool
    reason: str = ""
    keep_current: bool = False


class Replanner:
    def __init__(self, cfg: ReplanConfig | None = None) -> None:
        self.cfg = cfg or ReplanConfig()
        self._last_plan_ns: int | None = None
        self._last_plan_id: int | None = None

    def note_plan(self, plan: PathPlan) -> None:
        self._last_plan_ns = plan.stamp_ns
        self._last_plan_id = plan.plan_id

    def should_replan(
        self,
        now_ns: int,
        plan: PathPlan | None,
        cost: np.ndarray,
        map_version: int,
        path_rc: np.ndarray | None,
        cross_track_m: float = 0.0,
        current_rc: np.ndarray | None = None,
    ) -> ReplanDecision:
        if plan is None:
            return ReplanDecision(True, "no plan")

        # "partial" is a normal state: the goal is outside the observed window and
        # the plan targets the closest known-free cell. Only a failed plan forces
        # a replan.
        if plan.status == "infeasible":
            return ReplanDecision(True, "plan infeasible")

        if cross_track_m > self.cfg.cross_track_abort_m:
            return ReplanDecision(True, f"cross-track {cross_track_m:.2f} m")

        map_changed = plan.map_version != map_version
        if path_rc is not None and len(path_rc) > 0:
            rows, cols = cost.shape
            path = np.asarray(path_rc)
            start = 0
            if current_rc is not None:
                robot = np.asarray(current_rc, dtype=float).reshape(1, 2)
                start = int(np.argmin(np.sum((path[:, :2] - robot) ** 2, axis=1)))
            seg = path[start : start + self.cfg.lookahead_cells]
            for r, c in seg:
                r, c = int(round(r)), int(round(c))
                if not (0 <= r < rows and 0 <= c < cols) or not np.isfinite(cost[r, c]):
                    return ReplanDecision(True, "path blocked ahead")

        # A global version bump may come from newly observed cells far away from
        # the active path. Rate-limit refreshes to the follower's control cadence;
        # the safe current plan can remain active until its replacement succeeds.
        # Without both pieces of geometry, retain the old conservative behaviour.
        if map_changed and (path_rc is None or len(path_rc) == 0 or current_rc is None):
            return ReplanDecision(True, f"map version {plan.map_version} -> {map_version}")

        if self._last_plan_ns is not None:
            elapsed = (now_ns - self._last_plan_ns) / 1e9
            if map_changed and elapsed >= self.cfg.map_change_period_s:
                return ReplanDecision(True, "map update", keep_current=True)
            if elapsed >= self.cfg.period_s:
                return ReplanDecision(True, "periodic", keep_current=True)

        return ReplanDecision(False)

    def reset(self) -> None:
        self._last_plan_ns = None
        self._last_plan_id = None
