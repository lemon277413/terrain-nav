"""End-to-end navigation pipeline: points in, velocity command out.

This is the only place that assembles the layers. Adapters (MuJoCo, DOBOT,
replay) supply ``(now_ns, pose, points_world)``; everything else is pure.

Order matters:

    points -> occupancy (ray cast) -> elevation (surface) -> traversability
           -> FSM -> (re)plan -> simplify -> smooth -> follow -> command

Unknown is never planned through: the planning domain is exactly
``known & free`` from the traversability layer.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable

import numpy as np
from scipy import ndimage

from terrain_nav.core.control.motion_link import MotionLink
from terrain_nav.core.control.path_follower import FollowerConfig, PathFollower
from terrain_nav.core.mapping.elevation import ElevationMap, ElevationParams
from terrain_nav.core.mapping.occupancy import LogOddsParams, OccupancyGrid
from terrain_nav.core.mapping.traversability import Traversability, TraversabilityParams
from terrain_nav.core.mission.dock import DockConfig, DockOutput, Docking
from terrain_nav.core.planning.astar import astar
from terrain_nav.core.planning.footprint import Footprint, FootprintSpec, ground_grid_from_elevation
from terrain_nav.core.planning.replanner import ReplanConfig, Replanner
from terrain_nav.core.planning.simplify import simplify_path
from terrain_nav.core.planning.smooth import smooth_path
from terrain_nav.core.planning.speed_profile import SpeedParams, v_terrain
from terrain_nav.core.safety.state_machine import Health, SafetyFSM, State, Thresholds
from terrain_nav.core.types import CommandExecutionStatus, PathPlan, VelocityCommand


@dataclass(frozen=True)
class PipelineConfig:
    elev_origin: np.ndarray = field(default_factory=lambda: np.array([-2.0, -2.0]))
    elev_dims: tuple[int, int] = (240, 240)  # 12 m x 12 m at 0.05 m
    occ_origin: np.ndarray = field(default_factory=lambda: np.array([-3.0, -3.0, 0.0]))
    occ_dims: tuple[int, int, int] = (180, 180, 25)  # 18 m x 18 m x 2.5 m at 0.10 m
    v_max: float = 1.0
    # A forward camera cannot see the floor directly beneath the robot, so the
    # start cell is never observed and nothing can be planned. The robot is
    # physically supported there, so seeding a small patch is justified. This is
    # an explicit assumption, recorded here and in the runbook.
    seed_radius: float = 0.55  # must cover the footprint half-diagonal (0.49 m)
    # The camera's near edge sits at ~0.87 m (camera height 0.49 m, 45 deg down),
    # leaving a blind strip between the footprint and the first observation. It
    # is cleared explicitly, bounded to this length. ASSUMPTION: that strip is
    # flat at the robot's current ground height. A step closer than
    # `seed_length` is invisible and will be walked into.
    seed_length: float = 0.95
    seed_halfwidth: float = 0.30


# A plan shorter than this is assumed to be the seeded blind-zone strip, not
# evidence that the way ahead is known.
MIN_PLAN_LENGTH = 1.0

# Connectivity used when retargeting an unreachable goal: 4-connected is a
# conservative subset of A*'s corner-rule connectivity, so every cell inside
# the robot's component is guaranteed to be plannable.
_FOUR_CONNECTED = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], bool)

# Heuristic weight for the planning queries issued here. Measured on the narrow
# scene (4 m corridor, 200x120 grid): w=2 needs 96-237 ms per query and misses
# the 30 ms budget, w=8 succeeds. A high weight is grossly inadmissible: it can
# prefer a higher-cost (and therefore less conservative) route when a cheaper
# one exists. The cost field, lethal mask and diagonal corner rule still apply
# unchanged, so the path never leaves the planning domain; only optimality and
# the preference for low-cost cells are traded for latency.
PLAN_WEIGHT = 8.0


@dataclass
class PipelineOutput:
    state: State
    command: VelocityCommand | None = None
    plan: PathPlan | None = None
    dock: DockOutput | None = None
    reason: str = ""


class NavigationPipeline:
    def __init__(
        self,
        goal_xy: np.ndarray,
        cfg: PipelineConfig | None = None,
        *,
        elevation_params: ElevationParams | None = None,
        traversability_params: TraversabilityParams | None = None,
        speed_params: SpeedParams | None = None,
        follower_cfg: FollowerConfig | None = None,
        footprint_spec: FootprintSpec | None = None,
        replan_cfg: ReplanConfig | None = None,
        fsm_thresholds: Thresholds | None = None,
        dock_cfg: DockConfig | None = None,
        diagnostic_sink: Callable[[dict[str, object]], None] | None = None,
    ) -> None:
        self.cfg = cfg or PipelineConfig()
        self.goal = np.asarray(goal_xy, float)[:2]

        self.elev = ElevationMap(self.cfg.elev_origin, self.cfg.elev_dims, elevation_params or ElevationParams())
        self.occ = OccupancyGrid(0.10, self.cfg.occ_origin, self.cfg.occ_dims, LogOddsParams())
        self.trav = Traversability(traversability_params)
        self.footprint = Footprint(footprint_spec)
        self.follower = PathFollower(follower_cfg, speed_params)
        self.replanner = Replanner(replan_cfg)
        self.fsm = SafetyFSM(fsm_thresholds)
        self.speed = speed_params or SpeedParams()
        self.docking = Docking(self.goal, None, dock_cfg)

        self._plan: PathPlan | None = None
        self._plan_rc: np.ndarray | None = None
        self._plan_id = 0
        self._command_id = 0
        self._clearance: np.ndarray | None = None
        self._last_lethal: np.ndarray | None = None
        self._diagnostic_sink = diagnostic_sink

    def _diag(self, event: str, **fields: object) -> None:
        """Emit an optional read-only diagnostic event.

        The sink is deliberately passive: it receives values already computed
        by the production path and must never trigger another planning query.
        """
        if self._diagnostic_sink is not None:
            self._diagnostic_sink({"event": event, **fields})

    # ------------------------------------------------------------------ #

    def _update_maps(self, points_world: np.ndarray, now_ns: int, sensor_origin: np.ndarray, ground_z: float) -> None:
        pts = np.atleast_2d(np.asarray(points_world, float))
        if len(pts) == 0:
            return
        # Ray casting is the hot path; bound the work per frame.
        self.occ.integrate_points(sensor_origin, pts, max_range=8.0, max_points=4000)
        self.elev.integrate_points(pts, now_ns, robot_ground_z=ground_z)

    def _support_region(
        self, pose: np.ndarray
    ) -> tuple[int, int, int, int, np.ndarray] | None:
        """Cells the robot stands on plus the blind strip its camera cannot see.

        Returns ``(i0, i1, j0, j1, inside)``. The region is a disc of
        ``seed_radius`` PLUS a forward rectangle of ``seed_length``. The slice
        must be sized by the larger of the two, otherwise the rectangle beyond
        ``seed_radius`` is clipped and the blind strip between the footprint and
        the first camera return stays unknown -- which disconnects the start
        region from the observed floor.

        Shared by `_seed_under_robot` and `_apply_support_to_cost` so the
        elevation assumption and the planning-domain support cannot diverge.
        """
        r = self.cfg.seed_radius
        if r <= 0:
            return None
        e = self.elev
        res = e.params.resolution
        reach = max(r, float(self.cfg.seed_length))
        i0 = max(0, int(np.floor((pose[0] - reach - e.origin[0]) / res)))
        i1 = min(e.dims[0], int(np.ceil((pose[0] + reach - e.origin[0]) / res)) + 1)
        j0 = max(0, int(np.floor((pose[1] - reach - e.origin[1]) / res)))
        j1 = min(e.dims[1], int(np.ceil((pose[1] + reach - e.origin[1]) / res)) + 1)
        if i0 >= i1 or j0 >= j1:
            return None

        xs = e.origin[0] + (np.arange(i0, i1) + 0.5) * res
        ys = e.origin[1] + (np.arange(j0, j1) + 0.5) * res
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        dx, dy = X - pose[0], Y - pose[1]
        yaw = float(pose[2]) if len(pose) > 2 else 0.0
        fwd = dx * np.cos(yaw) + dy * np.sin(yaw)
        lat = -dx * np.sin(yaw) + dy * np.cos(yaw)
        inside = (dx * dx + dy * dy <= r * r) | (
            (fwd >= 0.0) & (fwd <= self.cfg.seed_length) & (np.abs(lat) <= self.cfg.seed_halfwidth)
        )
        return i0, i1, j0, j1, inside

    def _apply_support(
        self,
        cost: np.ndarray,
        lethal: np.ndarray,
        clearance_blocked: np.ndarray,
        pose: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Keep the robot-local support patch inside the planning domain.

        The forward camera cannot observe the floor under or immediately ahead
        of the robot, so those cells are declared flat at the measured body
        height (the same assumption `_seed_under_robot` makes for the elevation
        map). Without this, once the robot stands still for longer than
        ``fresh_max_s`` its support cells expire, ``cost[start]`` becomes inf and
        no plan can ever be produced again -- a permanent freeze that is not a
        terrain judgement.

        The support domain never overrides a map judgement: cells that are
        lethal, or blocked by the 3D clearance check, stay blocked. The returned
        free mask is the single feasibility mask used by planning, frontier and
        the path follower, so a cell opened here is visible to all three.

        The assumption is bounded to the same geometry as the seed and is
        re-asserted every tick from the measured body height.
        """
        free = np.isfinite(cost)
        reg = self._support_region(pose)
        if reg is None:
            return cost, free
        i0, i1, j0, j1, inside = reg
        sub = cost[i0:i1, j0:j1]
        open_cells = (
            inside
            & ~np.isfinite(sub)
            & ~lethal[i0:i1, j0:j1]
            & ~clearance_blocked[i0:i1, j0:j1]
        )
        if not np.any(open_cells):
            return cost, free
        # Copy, never mutate the caller's array in place (a caller may pass a
        # view of a shared map).
        out = cost.copy()
        out[i0:i1, j0:j1][open_cells] = 1.0
        free[i0:i1, j0:j1] |= open_cells
        return out, free

    def _seed_under_robot(self, pose: np.ndarray, ground_z: float, now_ns: int) -> None:
        r = self.cfg.seed_radius
        if r <= 0 or not np.isfinite(ground_z):
            return
        reg = self._support_region(pose)
        if reg is None:
            return
        i0, i1, j0, j1, inside = reg
        e = self.elev

        # Cells seen only once are still unconfirmed (hits < min_hits). In the
        # blind zone they must be seeded too, otherwise a single stray return
        # permanently blocks the strip between the footprint and the first
        # confirmed observation.
        todo = inside & (e.hits[i0:i1, j0:j1] < e.params.min_hits)
        if not np.any(todo):
            return
        e.h[i0:i1, j0:j1][todo] = ground_z
        e.var[i0:i1, j0:j1][todo] = e.params.var_min
        e.hits[i0:i1, j0:j1][todo] = e.params.min_hits
        e.last_update_ns[i0:i1, j0:j1][todo] = now_ns
        e._initialised[i0:i1, j0:j1][todo] = True

    def _clearance_map(self) -> np.ndarray:
        ground = ground_grid_from_elevation(
            self.elev.h,
            self.elev.origin,
            self.elev.params.resolution,
            self.occ.dims[:2],
            self.occ.origin,
            self.occ.resolution,
        )
        return self.occ.clearance_above(ground)

    def _apply_clearance_to_cost(
        self, cost: np.ndarray, height: float = 0.60, *, return_blocked: bool = False
    ):
        """Fold the 3D clearance into the 2D cost grid.

        Without this the planner would happily run under a bar or through a wall
        whose surface was never absorbed into the elevation map. With
        ``return_blocked`` the clearance-blocked mask is returned too, so the
        caller can keep clearance authoritative over the robot-local support
        domain and can compute map-only blocking for ``map_version``.
        """
        if self._clearance is None:
            if return_blocked:
                return cost, np.zeros(cost.shape, bool)
            return cost
        nx, ny = self.elev.dims
        res_e = self.elev.params.resolution
        xs = self.elev.origin[0] + (np.arange(nx) + 0.5) * res_e
        ys = self.elev.origin[1] + (np.arange(ny) + 0.5) * res_e
        ix = np.floor((xs - self.occ.origin[0]) / self.occ.resolution).astype(int)
        iy = np.floor((ys - self.occ.origin[1]) / self.occ.resolution).astype(int)
        ix_c = np.clip(ix, 0, self.occ.dims[0] - 1)
        iy_c = np.clip(iy, 0, self.occ.dims[1] - 1)
        clr = self._clearance[np.ix_(ix_c, iy_c)]
        blocked = ~np.isfinite(clr) | (clr < height)
        out = cost.copy()
        out[blocked] = np.inf
        if return_blocked:
            return out, blocked
        return out

    def _plan_reduced_horizon(
        self,
        cost: np.ndarray,
        start_rc: np.ndarray,
        goal_rc: np.ndarray,
        horizon_m: float = 2.0,
        lab: np.ndarray | None = None,
        diagnostics: dict[str, object] | None = None,
    ) -> list[tuple[int, int]] | None:
        """Plan to the reachable cell within ``horizon_m`` that is closest to the goal.

        Used only when the full-horizon A* exhausts its time budget. The cell is
        taken from the start's 4-connected component, so it is always plannable
        under A*'s corner rule. ``lab`` may be supplied by the caller to avoid
        labelling the same cost grid twice.
        """
        if lab is None:
            finite = np.isfinite(cost)
            lab, _ = ndimage.label(finite, structure=_FOUR_CONNECTED)
        comp = lab == lab[int(start_rc[0]), int(start_rc[1])]
        if not np.any(comp):
            return None
        rr, cc = np.nonzero(comp)
        dist_cells = np.hypot(rr - start_rc[0], cc - start_rc[1])
        # Exclude the start cell itself: if the goal lies behind the reachable
        # region, the nearest component cell is the start, and a one-cell path
        # would be discarded downstream -- silently producing no plan even
        # though many cells are reachable. Require a minimum progress.
        near = (dist_cells * self.elev.params.resolution <= horizon_m) & (dist_cells >= 2.0)
        if not np.any(near):
            return None
        rr, cc = rr[near], cc[near]
        d2 = (rr - goal_rc[0]) ** 2 + (cc - goal_rc[1]) ** 2
        k = int(np.argmin(d2))
        target = (int(rr[k]), int(cc[k]))
        if diagnostics is None:
            return astar(cost, tuple(int(v) for v in start_rc), target, weight=PLAN_WEIGHT)
        return astar(
            cost,
            tuple(int(v) for v in start_rc),
            target,
            weight=PLAN_WEIGHT,
            diagnostics=diagnostics,
        )

    def _world_to_elev_rc(self, xy: np.ndarray) -> np.ndarray:
        return np.floor((np.atleast_2d(xy) - self.elev.origin) / self.elev.params.resolution).astype(int)

    def _elev_rc_to_world(self, rc: np.ndarray) -> np.ndarray:
        rc = np.atleast_2d(np.asarray(rc, float))
        return self.elev.origin + (rc + 0.5) * self.elev.params.resolution

    def _world_to_occ_rc(self, xy: np.ndarray) -> np.ndarray:
        rc = np.floor((np.atleast_2d(xy) - self.occ.origin[:2]) / self.occ.resolution).astype(int)
        return rc

    # ------------------------------------------------------------------ #

    def _nearest_frontier(self, free: np.ndarray, start_rc: np.ndarray, goal_rc: np.ndarray) -> np.ndarray | None:
        """Known-free cell adjacent to anything not free, closest to the goal.

        With a narrow forward camera the map advances only as the robot moves,
        so exploration must be able to creep to the edge of what is known. That
        is exactly the "move while mapping" behaviour the standard elevatio
        mapping stacks rely on (elevation_mapping_cupy accepts a 0.5 m near
        blind zone as a design premise).
        """
        pad = np.zeros((free.shape[0] + 2, free.shape[1] + 2), bool)
        pad[1:-1, 1:-1] = free
        not_free = ~pad
        adj = np.zeros_like(free)
        adj |= free & not_free[:-2, 1:-1]
        adj |= free & not_free[2:, 1:-1]
        adj |= free & not_free[1:-1, :-2]
        adj |= free & not_free[1:-1, 2:]
        rr, cc = np.nonzero(adj)
        if len(rr) == 0:
            return None
        # Rank by distance to the ROBOT, not to the goal. Ranking by the goal
        # picked frontier cells off to the side (y ~ 1.1) that were isolated
        # islands, and every A* call failed. The frontier immediately ahead is
        # by construction adjacent to the robot's own patch, hence reachable.
        d_robot = (rr - start_rc[0]) ** 2 + (cc - start_rc[1]) ** 2
        d_goal = (rr - goal_rc[0]) ** 2 + (cc - goal_rc[1]) ** 2
        # Reachability first (near the robot), progress second. Pure
        # robot-distance drifts sideways; pure goal-distance picks islands.
        order = np.argsort(d_robot + 0.3 * d_goal)[:8]
        return [(int(rr[k]), int(cc[k])) for k in order]

    def _make_plan(
        self,
        now_ns: int,
        start_xy: np.ndarray,
        cost: np.ndarray,
        target_world: np.ndarray | None = None,
    ) -> PathPlan | None:
        start_rc = self._world_to_elev_rc(start_xy)[0]
        goal_rc = self._world_to_elev_rc(np.asarray(target_world, float) if target_world is not None else self.goal)[0]
        requested_goal_rc = goal_rc.copy()
        rows, cols = cost.shape

        def fail(reason: str, **fields: object) -> None:
            if self._diagnostic_sink is None:
                return
            self._diag(
                "plan",
                now_ns=int(now_ns),
                outcome="fail",
                reason=reason,
                target="frontier" if target_world is not None else "goal",
                start_rc=[int(v) for v in start_rc],
                requested_goal_rc=[int(v) for v in requested_goal_rc],
                selected_goal_rc=[int(v) for v in goal_rc],
                **fields,
            )

        if not (0 <= start_rc[0] < rows and 0 <= start_rc[1] < cols):
            fail("start_out_of_bounds")
            return None
        if not np.isfinite(cost[start_rc[0], start_rc[1]]):
            fail("start_blocked")
            return None

        # The goal is usually outside the observed window or behind a blocked
        # band. Requiring the goal cell itself to be free and reachable would
        # make the robot refuse to move at all. Instead aim at the reachable
        # known-free cell closest to the goal and let replanning advance it as
        # the map grows. The plan is marked "partial" so the caller knows.
        finite = np.isfinite(cost)
        if not np.any(finite):
            fail("empty_domain")
            return None
        # One labelling pass is shared by the unreachable-goal retarget and the
        # reduced-horizon fallback below (the label map is passed down).
        lab, _ = ndimage.label(finite, structure=_FOUR_CONNECTED)
        sid = lab[int(start_rc[0]), int(start_rc[1])]
        goal_in_bounds = 0 <= goal_rc[0] < rows and 0 <= goal_rc[1] < cols
        # A finite goal in another component is just as unreachable as an
        # unknown one; gating only on `finite(goal)` used to send that case to
        # the shortened fallback while still reporting status="ok".
        goal_reachable = bool(
            goal_in_bounds
            and finite[goal_rc[0], goal_rc[1]]
            and lab[int(goal_rc[0]), int(goal_rc[1])] == sid
        )
        status = "ok"
        if not goal_reachable:
            comp = lab == sid
            rr, cc = np.nonzero(comp)
            if rr.size == 0:
                fail("empty_start_component")
                return None
            # Exclude the start cell and its immediate neighbours: when the
            # goal lies behind the reachable region the closest component cell
            # is the start itself, and the resulting one-cell path is discarded
            # downstream -- silently producing no plan even though many cells
            # are reachable.
            dist_cells = np.hypot(rr - start_rc[0], cc - start_rc[1])
            keep = dist_cells >= 2.0
            if not np.any(keep):
                fail("no_progress_target")
                return None
            rr, cc = rr[keep], cc[keep]
            d2 = (rr - goal_rc[0]) ** 2 + (cc - goal_rc[1]) ** 2
            k = int(np.argmin(d2))
            goal_rc = np.array([rr[k], cc[k]])
            status = "partial"

        full_stats: dict[str, object] | None = {} if self._diagnostic_sink is not None else None
        fallback_stats: dict[str, object] | None = {} if self._diagnostic_sink is not None else None
        if full_stats is None:
            raw = astar(cost, tuple(start_rc), tuple(goal_rc), weight=PLAN_WEIGHT)
        else:
            raw = astar(
                cost,
                tuple(start_rc),
                tuple(goal_rc),
                weight=PLAN_WEIGHT,
                diagnostics=full_stats,
            )
        fallback_used = raw is None
        if raw is None:
            # A full-horizon search over a 200x120 grid with a noisy cost
            # field does not fit the 30 ms budget (evidence: diag_live shows
            # the same query succeeds with a 5 s budget). A shorter plan is
            # sufficient because the pipeline replans every tick anyway.
            raw = self._plan_reduced_horizon(
                cost,
                start_rc,
                goal_rc,
                lab=lab,
                diagnostics=fallback_stats,
            )
            if raw is not None:
                status = "partial"
        if raw is None:
            fail(
                "astar_failed",
                full_astar=full_stats,
                fallback_astar=fallback_stats,
            )
            return None

        rc = np.asarray(raw, float)
        if len(rc) < 3:
            # A one- or two-cell "plan" means nothing has been observed. Refusing
            # it keeps MAP_BUILD from declaring victory on the seeded patch.
            fail(
                "path_too_short",
                raw_cells=int(len(rc)),
                full_astar=full_stats,
                fallback_astar=fallback_stats,
            )
            return None
        simplified = simplify_path(rc, cost)
        world = self._elev_rc_to_world(simplified)
        if len(world) < 2:
            fail(
                "simplified_path_too_short",
                raw_cells=int(len(rc)),
                full_astar=full_stats,
                fallback_astar=fallback_stats,
            )
            return None
        yaws = self._path_yaws(world)

        def validator(candidate_world: np.ndarray) -> bool:
            if self._clearance is None:
                return False
            occ_rc = self._world_to_occ_rc(candidate_world[:, :2])
            yaw_list = self._path_yaws(candidate_world)
            return self.footprint.sweep_free(self._clearance, occ_rc, yaw_list, height=0.60)

        smoothed = smooth_path(world, validator, radius=0.20 / self.elev.params.resolution, samples=6)
        if not validator(smoothed):
            smoothed = world

        speeds = self._speed_limits(smoothed, cost)

        self._plan_id += 1
        plan = PathPlan(
            stamp_ns=now_ns,
            plan_id=self._plan_id,
            map_version=self.elev.map_version,
            waypoints=smoothed,
            headings=self._path_yaws(smoothed),
            speed_limits=speeds,
            curvature=np.zeros(len(smoothed)),
            posture=np.zeros(len(smoothed), np.int8),
            goal_xy=self.goal.copy(),
            status=status,
        )
        if self._diagnostic_sink is not None:
            self._diag(
                "plan",
                now_ns=int(now_ns),
                outcome="ok",
                reason="fallback" if fallback_used else "full",
                target="frontier" if target_world is not None else "goal",
                start_rc=[int(v) for v in start_rc],
                requested_goal_rc=[int(v) for v in requested_goal_rc],
                selected_goal_rc=[int(v) for v in goal_rc],
                status=status,
                plan_id=int(plan.plan_id),
                raw_cells=int(len(rc)),
                waypoints=int(len(plan.waypoints)),
                full_astar=full_stats,
                fallback_astar=fallback_stats if fallback_used else None,
            )
        return plan

    def _path_yaws(self, path: np.ndarray) -> np.ndarray:
        p = np.atleast_2d(path)
        if len(p) < 2:
            return np.zeros(len(p))
        d = np.diff(p[:, :2], axis=0)
        yaw = np.arctan2(d[:, 1], d[:, 0])
        return np.concatenate([yaw, yaw[-1:]])

    def _speed_limits(self, path: np.ndarray, cost: np.ndarray) -> np.ndarray:
        rows, cols = cost.shape
        rc = self._world_to_elev_rc(path[:, :2])
        speeds = np.full(len(path), self.cfg.v_max)
        for i, (r, c) in enumerate(rc):
            if 0 <= r < rows and 0 <= c < cols:
                cell_cost = cost[r, c]
                if np.isfinite(cell_cost):
                    speeds[i] = self.cfg.v_max * float(np.clip(2.0 / max(cell_cost, 1.0), 0.2, 1.0))
        return speeds

    # ------------------------------------------------------------------ #

    def tick(
        self,
        now_ns: int,
        pose_xyyaw: np.ndarray,
        points_world: np.ndarray,
        *,
        pose_confidence: float = 1.0,
        sensor_age_s: float = 0.0,
        dt: float = 0.1,
        ground_z: float = 0.0,
    ) -> PipelineOutput:
        pose = np.asarray(pose_xyyaw, float)
        sensor_origin = np.array([pose[0], pose[1], ground_z + 0.40])

        self._seed_under_robot(pose, ground_z, now_ns)
        self._update_maps(points_world, now_ns, sensor_origin, ground_z)
        result = self.trav.compute(self.elev, now_ns)
        self._clearance = self._clearance_map()

        map_cost, clearance_blocked = self._apply_clearance_to_cost(result.cost, return_blocked=True)
        # Any change to what is blocked in the MAP invalidates plans computed on
        # the old map. The support domain is pose-dependent, so it is excluded:
        # otherwise map_version would bump whenever the robot moves.
        blocked_now = ~np.isfinite(map_cost)

        # Re-assert the robot-local support patch so a stationary robot does not
        # lose the ability to plan or to be commanded (see `_apply_support`).
        # Clearance and lethal always win over the support assumption.
        cost, free_final = self._apply_support(map_cost, result.lethal, clearance_blocked, pose)
        if self._last_lethal is None or not np.array_equal(self._last_lethal, blocked_now):
            self.elev.bump_map_version()
            self._last_lethal = blocked_now.copy()

        health = Health(
            depth_age_s=sensor_age_s,
            lidar_age_s=0.0,
            pose_age_s=sensor_age_s,
            imu_age_s=0.0,
            pose_valid=True,
            pose_confidence=pose_confidence,
        )

        if self._plan is not None:
            current_rc = self._world_to_elev_rc(pose[:2])[0]
            decision = self.replanner.should_replan(
                now_ns,
                self._plan,
                cost,
                self.elev.map_version,
                self._plan_rc,
                current_rc=current_rc,
            )
            if decision.needed:
                if self._diagnostic_sink is not None:
                    self._diag(
                        "replan",
                        now_ns=int(now_ns),
                        reason=decision.reason,
                        plan_id=int(self._plan.plan_id),
                        plan_map_version=int(self._plan.map_version),
                        map_version=int(self.elev.map_version),
                    )
                if decision.keep_current:
                    replacement = self._make_plan(now_ns, pose[:2], cost)
                    if replacement is not None:
                        self._plan = replacement
                        self._plan_rc = self._world_to_elev_rc(replacement.waypoints[:, :2])
                        self.replanner.note_plan(replacement)
                else:
                    self._plan = None

        if self._plan is None:
            new_plan = self._make_plan(now_ns, pose[:2], cost)
            self._plan = new_plan
            self._plan_rc = None if new_plan is None else self._world_to_elev_rc(new_plan.waypoints[:, :2])
            if new_plan is not None:
                self.replanner.note_plan(new_plan)

        # MAP_BUILD must not be satisfied by the seeded strip alone: a plan
        # shorter than MIN_PLAN_LENGTH means nothing has really been observed.
        # The same plan is still followed in NAVIGATE, where a short final leg
        # is exactly what we want.
        plan_len = 0.0
        if self._plan is not None and len(self._plan.waypoints) > 1:
            plan_len = float(
                np.sum(np.linalg.norm(np.diff(self._plan.waypoints[:, :2], axis=0), axis=1))
            )
        health.free_path_available = self._plan is not None and plan_len >= MIN_PLAN_LENGTH
        health.braking_ok = health.free_path_available
        health.frontier_available = bool(
            self._nearest_frontier(
                np.isfinite(cost), self._world_to_elev_rc(pose[:2])[0], self._world_to_elev_rc(self.goal)[0]
            )
        )
        health.footprint_clear = self._footprint_clear_now(pose)

        state_before = self.fsm.state
        state = self.fsm.update(health, dt)
        if state is not state_before and self._diagnostic_sink is not None:
            self._diag(
                "fsm_transition",
                now_ns=int(now_ns),
                from_state=state_before.value,
                to_state=state.value,
                free_path_available=bool(health.free_path_available),
                braking_ok=bool(health.braking_ok),
                footprint_clear=bool(health.footprint_clear),
                frontier_available=bool(health.frontier_available),
            )

        # Exploration MUST produce motion, otherwise the robot never sees more
        # than its first frame: no map -> no NAVIGATE -> no motion -> no map.
        if state is State.EXPLORATION:
            # The frontier MUST be computed on the same mask the planner uses.
            # `result.free` and the clearance-filtered `cost` disagree exactly at
            # the map boundary -- where every frontier lives -- so using
            # `result.free` here produced frontiers that A* could never reach.
            goal_rc = self._world_to_elev_rc(self.goal)[0]
            candidates = (
                self._nearest_frontier(np.isfinite(cost), self._world_to_elev_rc(pose[:2])[0], goal_rc)
                or []
            )
            explore = None
            for cand in candidates:
                frontier_world = self._elev_rc_to_world(np.array(cand))[0]
                explore = self._make_plan(now_ns, pose[:2], cost, target_world=frontier_world)
                if explore is not None:
                    break
            if explore is None:
                return PipelineOutput(state=state, reason="no reachable frontier")
            explore = PathPlan(
                stamp_ns=explore.stamp_ns, plan_id=explore.plan_id, map_version=explore.map_version,
                waypoints=explore.waypoints, headings=explore.headings,
                speed_limits=np.minimum(explore.speed_limits, 0.35),
                curvature=explore.curvature, posture=explore.posture,
                goal_xy=explore.goal_xy, status=explore.status,
            )
            self._plan = explore
            self._plan_rc = self._world_to_elev_rc(explore.waypoints[:, :2])
            follow, cmd = self.follower.compute(
                explore, pose, free_final, self.elev.origin, self.elev.params.resolution,
                stamp_ns=now_ns,
            )
            if cmd is None:
                return PipelineOutput(state=state, plan=explore, reason=f"explore: {follow.reason}")
            self._command_id += 1
            return PipelineOutput(
                state=state,
                command=VelocityCommand(
                    stamp_ns=now_ns, command_id=self._command_id,
                    vx=cmd.vx, vy=cmd.vy, wz=cmd.wz,
                    plan_id=cmd.plan_id, map_version=cmd.map_version,
                ),
                plan=explore,
            )

        if state is not State.NAVIGATE or self._plan is None:
            return PipelineOutput(state=state, plan=self._plan, reason="no navigation command")

        follow, cmd = self.follower.compute(
            self._plan, pose, free_final, self.elev.origin, self.elev.params.resolution,
            stamp_ns=now_ns,
        )
        if follow.abort and state is State.NAVIGATE:
            if self._diagnostic_sink is not None:
                self._diag(
                    "follower_veto",
                    now_ns=int(now_ns),
                    reason=follow.reason,
                    cross_track=float(follow.cross_track),
                    free_ahead=float(follow.free_ahead),
                    distance_to_goal=float(follow.distance_to_goal),
                )
            self.fsm.state = State.REPLAN
            self._plan = None
            return PipelineOutput(state=self.fsm.state, reason=follow.reason)

        if cmd is None:
            # A follower veto is a plan failure, not a "wait and see". Leaving
            # the plan in place froze the robot at the origin forever.
            if state is State.NAVIGATE:
                if self._diagnostic_sink is not None:
                    self._diag(
                        "follower_veto",
                        now_ns=int(now_ns),
                        reason=follow.reason,
                        cross_track=float(follow.cross_track),
                        free_ahead=float(follow.free_ahead),
                        distance_to_goal=float(follow.distance_to_goal),
                    )
                self.fsm.state = State.REPLAN
                self._plan = None
            return PipelineOutput(state=self.fsm.state, plan=None, reason=follow.reason)

        self._command_id += 1
        cmd = VelocityCommand(
            stamp_ns=now_ns,
            command_id=self._command_id,
            vx=cmd.vx, vy=cmd.vy, wz=cmd.wz,
            plan_id=cmd.plan_id,
            map_version=cmd.map_version,
        )
        return PipelineOutput(state=state, command=cmd, plan=self._plan)

    def _footprint_clear_now(self, pose: np.ndarray) -> bool:
        if self._clearance is None:
            return False
        rc = self._world_to_occ_rc(pose[:2])[0]
        return self.footprint.is_free(self._clearance, (int(rc[0]), int(rc[1])), float(pose[2]), height=0.60)


def submit(link: MotionLink, output: PipelineOutput) -> CommandExecutionStatus | None:
    """Hand a pipeline command to the single motion sender."""
    if output.command is not None:
        link.submit(output.command)
        return None
    return None
