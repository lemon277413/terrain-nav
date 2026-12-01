"""Pure-pursuit path following with a braking-distance safety cap.

The follower emits velocity commands at 20 Hz. It never sends them itself --
``MotionLink`` is the only sender.

Two safety ideas live here (plan v3 §9.4 / §10):

* ``free_run_ahead`` measures the continuous known-free distance along the
  heading. Only observed free space counts; unknown is not free.
* ``v_safety`` caps speed so the braking distance fits inside that run. This is
  what replaces the old, contradictory "unknown cells are traversable at a
  penalty" rule.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from terrain_nav.core.planning.speed_profile import SpeedParams, v_safety
from terrain_nav.core.types import PathPlan, VelocityCommand


@dataclass(frozen=True)
class FollowerConfig:
    lookahead_base: float = 0.55
    lookahead_gain: float = 0.60
    lookahead_min: float = 0.50
    lookahead_max: float = 1.40
    cross_track_gain: float = 0.80
    cross_track_correction_max: float = 0.20
    max_wz: float = 0.90
    v_max: float = 1.0
    goal_tolerance: float = 0.25
    cross_track_abort: float = 0.50
    free_step: float = 0.05
    free_max_distance: float = 4.0


@dataclass
class FollowResult:
    vx: float = 0.0
    wz: float = 0.0
    cross_track: float = 0.0
    distance_to_goal: float = float("inf")
    free_ahead: float = 0.0
    reached_goal: bool = False
    abort: bool = False
    reason: str = ""


def free_run_ahead(
    free: np.ndarray,
    origin_xy: np.ndarray,
    resolution: float,
    xy: np.ndarray,
    heading: float,
    max_distance: float = 4.0,
    step: float = 0.05,
) -> float:
    """Continuous known-free distance along ``heading`` from ``xy``.

    ``free`` is indexed ``free[row, col]`` with **row = x**, col = y, matching
    the elevation grid convention.
    """
    rows, cols = free.shape
    d = 0.0
    while d < max_distance:
        p = np.asarray(xy, float) + d * np.array([np.cos(heading), np.sin(heading)])
        r = int(np.floor((p[0] - origin_xy[0]) / resolution))
        c = int(np.floor((p[1] - origin_xy[1]) / resolution))
        if not (0 <= r < rows and 0 <= c < cols) or not free[r, c]:
            return d
        d += step
    return max_distance


def _closest_point(polyline: np.ndarray, p: np.ndarray) -> tuple[int, float, float]:
    """Return (segment index, t along segment, distance) of the closest point."""
    best = (0, 0.0, np.inf)
    for i in range(len(polyline) - 1):
        a, b = polyline[i], polyline[i + 1]
        ab = b - a
        denom = float(ab @ ab)
        t = 0.0 if denom < 1e-12 else float(np.clip((p - a) @ ab / denom, 0.0, 1.0))
        q = a + t * ab
        dist = float(np.linalg.norm(p - q))
        if dist < best[2]:
            best = (i, t, dist)
    return best


def _point_at_distance(polyline: np.ndarray, start_seg: int, start_t: float, s: float) -> np.ndarray:
    remaining = s
    i = start_seg
    while i < len(polyline) - 1:
        a, b = polyline[i], polyline[i + 1]
        seg_len = float(np.linalg.norm(b - a))
        travelled = start_t * seg_len if i == start_seg else 0.0
        if remaining + travelled <= seg_len:
            t = (travelled + remaining) / max(seg_len, 1e-9)
            return a + t * (b - a)
        remaining -= seg_len - travelled
        i += 1
    return polyline[-1]


class PathFollower:
    def __init__(
        self,
        cfg: FollowerConfig | None = None,
        speed_params: SpeedParams | None = None,
    ) -> None:
        self.cfg = cfg or FollowerConfig()
        self.speed = speed_params or SpeedParams()

    def compute(
        self,
        plan: PathPlan,
        pose_xyyaw: np.ndarray,
        free: np.ndarray,
        map_origin_xy: np.ndarray,
        map_resolution: float,
        *,
        stamp_ns: int = 0,
        command_id: int = 0,
    ) -> tuple[FollowResult, VelocityCommand | None]:
        c = self.cfg
        path = np.asarray(plan.waypoints, float)
        if len(path) < 2:
            return FollowResult(abort=True, reason="path too short"), None

        p = np.asarray(pose_xyyaw, float)
        xy = p[:2]
        yaw = float(p[2])
        goal = path[-1, :2]
        dist_goal = float(np.linalg.norm(goal - xy))

        seg, t, cross = _closest_point(path[:, :2], xy)
        if cross > c.cross_track_abort:
            return FollowResult(cross_track=cross, distance_to_goal=dist_goal, abort=True,
                                reason="cross-track"), None

        if dist_goal <= c.goal_tolerance:
            return FollowResult(cross_track=cross, distance_to_goal=dist_goal, reached_goal=True), None

        v_ref = float(plan.speed_limits[seg]) if len(plan.speed_limits) > seg else c.v_max
        v_ref = min(v_ref, c.v_max)

        ld = float(np.clip(c.lookahead_base + c.lookahead_gain * v_ref, c.lookahead_min, c.lookahead_max))
        target = _point_at_distance(path[:, :2], seg, t, ld)

        dx, dy = target[0] - xy[0], target[1] - xy[1]
        local_x = np.cos(yaw) * dx + np.sin(yaw) * dy
        local_y = -np.sin(yaw) * dx + np.cos(yaw) * dy

        if local_x <= 1e-6:
            # Target is behind us: rotate toward it instead of driving backwards.
            wz = float(np.clip(np.arctan2(local_y, local_x), -c.max_wz, c.max_wz))
            return self._result(0.0, wz, cross, dist_goal, 0.0, "", stamp_ns, command_id, plan)

        kappa = 2.0 * local_y / (ld * ld)
        # The cross-track term must have the SAME sign as the pursuit term: both
        # push toward the path. (The plan wrote "wz = v*kappa - 0.8*e" without
        # fixing e's sign; taken literally it damps the correction.)
        corr = float(
            np.clip(
                c.cross_track_gain * local_y,
                -c.cross_track_correction_max,
                c.cross_track_correction_max,
            )
        )
        wz = float(np.clip(v_ref * kappa + corr, -c.max_wz, c.max_wz))

        heading = yaw
        run = free_run_ahead(
            free, map_origin_xy, map_resolution, xy, heading,
            max_distance=c.free_max_distance, step=c.free_step,
        )
        v_cap_safe = float(v_safety(np.array([run]), self.speed)[0])
        v = min(v_ref, v_cap_safe)

        if v < self.speed.v_stop_threshold:
            return FollowResult(
                vx=0.0, wz=wz, cross_track=cross, distance_to_goal=dist_goal,
                free_ahead=run, reason="insufficient free run",
            ), None

        result = self._result(v, wz, cross, dist_goal, run, "", stamp_ns, command_id, plan)
        return result[0], result[1]

    def _result(
        self, vx: float, wz: float, cross: float, dist_goal: float, run: float, reason: str,
        stamp_ns: int, command_id: int, plan: PathPlan,
    ) -> tuple[FollowResult, VelocityCommand]:
        res = FollowResult(
            vx=vx, wz=wz, cross_track=cross, distance_to_goal=dist_goal,
            free_ahead=run, reason=reason,
        )
        cmd = VelocityCommand(
            stamp_ns=stamp_ns, command_id=command_id, vx=vx, vy=0.0, wz=wz,
            plan_id=plan.plan_id, map_version=plan.map_version,
        )
        return res, cmd
