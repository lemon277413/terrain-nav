"""D1 v2: freeze the production planning input and A/B only the timing.

Fixes from the independent review:
  * captures through the pipeline's `diagnostic_sink` (selected_goal_rc, full/
    fallback astar outcome/expansions), not the requested goal;
  * replicates the planner query on the SELECTED goal;
  * records astar `diagnostics` so timeout / no_path / max_expansions differ;
  * replan test uses the real old-plan stamp and `current_rc`;
  * the cost copy happens after the real call (no cache warming bias);
  * repeated reduced-search timing checks and per-tick call counts.

Read-only: no production file is modified.

Run:
    python -m terrain_nav.tools.day_plan_freeze_ab --ticks 35 40 --steps 60 \
        --output-dir terrain_nav/runs/claude_followup_<id>
"""

from __future__ import annotations

import argparse
import contextlib
import hashlib
import json
import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "glfw")

import numpy as np  # noqa: E402
from scipy import ndimage  # noqa: E402

from terrain_nav.adapters.sim_mujoco.controller import PolicyController, reset_for_policy  # noqa: E402
from terrain_nav.adapters.sim_mujoco.model import DepthCamera  # noqa: E402
from terrain_nav.adapters.sim_mujoco.scenarios import compile_scene  # noqa: E402
from terrain_nav.core.mapping.traversability import Traversability  # noqa: E402
from terrain_nav.core.perception.depth import backproject, body_to_world, optical_to_body  # noqa: E402
from terrain_nav.core.pipeline import _FOUR_CONNECTED, NavigationPipeline  # noqa: E402
from terrain_nav.core.planning.astar import astar  # noqa: E402
from terrain_nav.core.planning.footprint import FootprintSpec  # noqa: E402
from terrain_nav.core.types import PathPlan  # noqa: E402
from terrain_nav.sim.run_sim import CAMERA_T, PIPE_CFG, robot_pose  # noqa: E402

TIMEOUTS = (1e-6, 0.03, 0.1, 1.0, 10.0)
REPEATS = 5
FIXED_MAX_EXPANSIONS = 60_000


def path_hash(path):
    if path is None:
        return None
    return hashlib.sha1(repr([(int(r), int(c)) for r, c in path]).encode()).hexdigest()[:12]


def capture_slope(ticks, steps):
    model, data = compile_scene("slope")
    reset_for_policy(model, data)
    ctrl = PolicyController(model, data)
    cam = DepthCamera(model, width=320, height=240)
    K = cam.intrinsics()

    events: list[dict] = []
    pipe = NavigationPipeline(
        goal_xy=np.array([4.0, 0.0]),
        cfg=PIPE_CFG,
        footprint_spec=FootprintSpec(0.75, 0.40, 0.05, 0.10),
        diagnostic_sink=lambda ev: events.append(ev),
    )
    targets = {int(t * 20_000_000) for t in ticks}
    captured: dict[int, dict] = {}
    calls: dict[int, int] = {}
    orig = pipe._make_plan
    orig_replan = pipe.replanner.should_replan
    replans: list[dict] = []
    validator_rows: list[dict] = []
    active_tick: dict[str, int | None] = {"tick": None}
    orig_sweep = pipe.footprint.sweep_free

    def sweep_spy(clearance, occ_rc, yaw_list, height=0.60):
        ok = orig_sweep(clearance, occ_rc, yaw_list, height=height)
        if active_tick["tick"] is not None:
            validator_rows.append({
                "tick": int(active_tick["tick"]), "ok": bool(ok),
                "waypoints": int(len(occ_rc)),
            })
        return ok

    pipe.footprint.sweep_free = sweep_spy

    def wrapper(now_ns, start_xy, cost, target_world=None):
        calls[now_ns] = calls.get(now_ns, 0) + 1
        is_target = now_ns in targets
        before = len(events)
        old = pipe._plan
        old_stamp = None if old is None else int(old.stamp_ns)
        if is_target:
            active_tick["tick"] = int(now_ns)
        plan = orig(now_ns, start_xy, cost, target_world)
        if is_target:
            active_tick["tick"] = None
        if is_target:
            plan_events = [e for e in events[before:] if e.get("event") == "plan"]
            cap = captured.get(now_ns)
            if cap is None:
                cap = {"now_ns": int(now_ns), "map_version": int(pipe.elev.map_version),
                       "old_plan": None if old is None else {
                           "plan_id": int(old.plan_id), "stamp_ns": old_stamp,
                           "status": old.status, "map_version": int(old.map_version),
                           "waypoints": np.asarray(old.waypoints, float).tolist()}}
                captured[now_ns] = cap
            if cap.get("plan_event") is None:
                cap["plan_event"] = plan_events[0] if plan_events else None
                cap["outcome"] = {
                    "plan_returned": plan is not None,
                    "status": None if plan is None else plan.status,
                    "waypoints": 0 if plan is None else int(len(plan.waypoints)),
                }
                cap["start_xy"] = np.asarray(start_xy, float).tolist()
                cap["target_world"] = None if target_world is None else np.asarray(target_world, float).tolist()
                cap["cost"] = cost.copy()
                cap["captured_at"] = "plan"
            cap.setdefault("map_version", int(pipe.elev.map_version))
        return plan

    def replan_spy(now_ns, plan, cost, map_version, path_rc, current_rc=None):
        d = orig_replan(now_ns, plan, cost, map_version, path_rc, current_rc=current_rc)
        if now_ns in targets and now_ns not in captured:
            captured[now_ns] = {
                "now_ns": int(now_ns),
                "start_xy": None,
                "target_world": None,
                "cost": cost.copy(),
                "map_version": int(map_version),
                "calls_at_tick": 0,
                "plan_event": None,
                "outcome": None,
                "old_plan": None if plan is None else {
                    "plan_id": int(plan.plan_id), "stamp_ns": int(plan.stamp_ns),
                    "status": plan.status, "map_version": int(plan.map_version),
                    "waypoints": np.asarray(plan.waypoints, float).tolist(),
                },
                "replans_before": [],
                "captured_at": "replan",
                "current_rc": None if current_rc is None else [int(v) for v in current_rc],
            }
        replans.append({
            "now_ns": int(now_ns), "plan_id": int(plan.plan_id),
            "needed": bool(d.needed), "reason": d.reason,
            "keep_current": bool(getattr(d, "keep_current", False)),
            "current_rc": None if current_rc is None else [int(v) for v in current_rc],
            "plan_map_version": int(plan.map_version), "map_version": int(map_version),
        })
        return d

    pipe._make_plan = wrapper
    pipe.replanner.should_replan = replan_spy

    for step in range(steps):
        pose = robot_pose(data)
        depth = cam.render_depth(data)
        pts = backproject(depth, K, min_range=0.25, max_range=5.0)
        pts = body_to_world(optical_to_body(pts, CAMERA_T), pose, height=float(data.qpos[2]))
        out = pipe.tick(step * 20_000_000, pose, pts, dt=0.02, ground_z=float(data.qpos[2]) - 0.39)
        if out.command is not None:
            ctrl.set_command(out.command.vx, out.command.vy, out.command.wz)
        else:
            ctrl.set_command(0.0, 0.0, 0.0)
        ctrl.step()
        if np.linalg.norm(np.array([4.0, 0.0]) - pose[:2]) < 0.25:
            break
    cam.close()
    for cap in captured.values():
        cap["replans_at_tick"] = [r for r in replans if r["now_ns"] == cap["now_ns"]]
        cap["calls_at_tick"] = calls.get(cap["now_ns"], 1)
        cap["validator_calls"] = [r for r in validator_rows if r["tick"] == cap["now_ns"]]
    return captured


@contextlib.contextmanager
def forced_astar_timeout(timeout_s):
    import terrain_nav.core.pipeline as pl

    real = pl.astar

    def wrapped(cost, start, goal, **kw):
        kw["timeout_s"] = timeout_s
        return real(cost, start, goal, **kw)

    pl.astar = wrapped
    try:
        yield
    finally:
        pl.astar = real


def retarget(cost, start_rc, goal_rc):
    """Replicate `_make_plan`'s selected-goal rule; returns (goal_rc, status)."""
    rows, cols = cost.shape
    finite = np.isfinite(cost)
    lab, _ = ndimage.label(finite, structure=_FOUR_CONNECTED)
    sid = lab[int(start_rc[0]), int(start_rc[1])]
    inb = 0 <= goal_rc[0] < rows and 0 <= goal_rc[1] < cols
    reachable = bool(inb and finite[goal_rc[0], goal_rc[1]]
                     and lab[int(goal_rc[0]), int(goal_rc[1])] == sid)
    if reachable:
        return np.asarray(goal_rc), "ok", lab
    rr, cc = np.nonzero(lab == sid)
    dist = np.hypot(rr - start_rc[0], cc - start_rc[1])
    keep = dist >= 2.0
    if not np.any(keep):
        return None, "no_target", lab
    rr, cc = rr[keep], cc[keep]
    d2 = (rr - goal_rc[0]) ** 2 + (cc - goal_rc[1]) ** 2
    k = int(np.argmin(d2))
    return np.array([rr[k], cc[k]]), "partial", lab


def analyse(cap, pipe):
    cost = cap["cost"]
    if cap.get("start_xy") is not None:
        start_rc = pipe._world_to_elev_rc(np.asarray(cap["start_xy"]))[0]
    else:
        start_rc = np.asarray(cap["current_rc"], int)
    requested = [120, 60]
    event = cap.get("plan_event") or {}
    selected = event.get("selected_goal_rc")
    if selected is None:
        # No production plan call at this tick: reproduce what _make_plan would
        # query from the requested goal via the same retarget rule.
        selected_rc_req = np.asarray(requested, int)
        replicated_req, req_status, lab0 = retarget(cost, start_rc, selected_rc_req)
        selected_rc = replicated_req if replicated_req is not None else selected_rc_req
        selected_source = "replicated_from_requested"
    else:
        selected_rc = np.asarray(selected, int)
        selected_source = "production"
    replicated, rep_status, lab = retarget(cost, start_rc, selected_rc)

    timing = {}
    for T in TIMEOUTS:
        full_stats = {}
        full = astar(cost, tuple(int(v) for v in start_rc), tuple(int(v) for v in selected_rc),
                     weight=8.0, timeout_s=T, diagnostics=full_stats)
        red_stats = {}
        with forced_astar_timeout(T):
            reduced = pipe._plan_reduced_horizon(cost, start_rc, selected_rc, lab=lab)
        red_ok = 0
        red_hashes = []
        for _ in range(REPEATS):
            with forced_astar_timeout(T):
                r = pipe._plan_reduced_horizon(cost, start_rc, selected_rc, lab=lab)
            red_ok += int(r is not None)
            red_hashes.append(path_hash(r))
        timing[f"{T:g}"] = {
            "full": path_hash(full), "full_len": None if full is None else len(full),
            "full_outcome": full_stats.get("outcome"), "full_expansions": full_stats.get("expansions"),
            "reduced": path_hash(reduced), "reduced_len": None if reduced is None else len(reduced),
            "reduced_success_repeats": red_ok, "reduced_repeats": REPEATS,
            "reduced_hashes": red_hashes,
        }

    fixed_stats = {}
    fixed = astar(cost, tuple(int(v) for v in start_rc), tuple(int(v) for v in selected_rc),
                  weight=8.0, timeout_s=1e9, max_expansions=FIXED_MAX_EXPANSIONS,
                  diagnostics=fixed_stats)
    fixed2_stats = {}
    fixed2 = astar(cost, tuple(int(v) for v in start_rc), tuple(int(v) for v in selected_rc),
                   weight=8.0, timeout_s=1e9, max_expansions=FIXED_MAX_EXPANSIONS,
                   diagnostics=fixed2_stats)

    replan = {}
    old = cap.get("old_plan")
    if old:
        wps = np.asarray(old["waypoints"], float)
        if wps.ndim == 2 and len(wps) >= 2:
            plan = PathPlan(
                stamp_ns=int(old["stamp_ns"]), plan_id=int(old["plan_id"]),
                map_version=int(old["map_version"]), waypoints=wps[:, :2],
                headings=np.zeros(len(wps)), speed_limits=np.ones(len(wps)),
                curvature=np.zeros(len(wps)), posture=np.zeros(len(wps), np.int8),
                goal_xy=np.array([4.0, 0.0]), status=old["status"],
            )
            pipe.replanner.note_plan(plan)
            rc = pipe._world_to_elev_rc(plan.waypoints[:, :2])
            d = pipe.replanner.should_replan(cap["now_ns"], plan, cost, cap["map_version"],
                                             rc, current_rc=start_rc)
            replan["old_plan"] = {"needed": bool(d.needed), "reason": d.reason,
                                  "keep_current": bool(getattr(d, "keep_current", False))}
    return {
        "now_ns": cap["now_ns"], "tick": cap["now_ns"] // 20_000_000,
        "start_rc": [int(start_rc[0]), int(start_rc[1])],
        "requested_goal_rc": requested,
        "selected_goal_rc": [int(v) for v in selected_rc],
        "selected_goal_rc_source": selected_source,
        "captured_at": cap.get("captured_at"),
        "has_plan_event": bool(event),
        "replicated_goal_rc": None if replicated is None else [int(v) for v in replicated],
        "replicated_status": rep_status,
        "map_version": cap["map_version"],
        "calls_at_tick": cap["calls_at_tick"],
        "outcome": cap["outcome"],
        "plan_event": event,
        "replans_at_tick": cap.get("replans_at_tick", []),
        "validator_calls": cap.get("validator_calls", []),
        "cost_finite_cells": int(np.isfinite(cost).sum()),
        "cost_hash": hashlib.sha1(np.ascontiguousarray(cost).tobytes()).hexdigest()[:12],
        "timing": timing,
        "fixed_work": {
            "max_expansions": FIXED_MAX_EXPANSIONS,
            "first": {"hash": path_hash(fixed), "outcome": fixed_stats.get("outcome"),
                      "expansions": fixed_stats.get("expansions")},
            "second": {"hash": path_hash(fixed2), "outcome": fixed2_stats.get("outcome"),
                       "expansions": fixed2_stats.get("expansions")},
        },
        "replan": replan,
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--ticks", type=int, nargs="+", default=[35, 40])
    ap.add_argument("--steps", type=int, default=60)
    ap.add_argument("--attempts", type=int, default=5)
    ap.add_argument("--output-dir", type=Path, required=True)
    args = ap.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    pipe = NavigationPipeline(goal_xy=np.array([4.0, 0.0]), cfg=PIPE_CFG)
    runs = []
    for attempt in range(1, args.attempts + 1):
        caps = capture_slope(args.ticks, args.steps)
        rows = [analyse(cap, pipe) for _, cap in sorted(caps.items())]
        covered = [r["tick"] for r in rows if r["has_plan_event"]]
        runs.append({"attempt": attempt, "ticks_with_plan_event": covered, "rows": rows})
        if all(t in covered for t in args.ticks):
            break

    payload = {"ticks": args.ticks, "attempts": len(runs), "runs": runs}
    with (args.output_dir / "d1_freeze_ab_v4.json").open("x", encoding="utf-8") as stream:
        json.dump(payload, stream, indent=1)
    print(json.dumps([
        {"attempt": r["attempt"], "covered": r["ticks_with_plan_event"],
         "rows": [{"tick": x["tick"], "captured_at": x["captured_at"],
                   "selected": x["selected_goal_rc"], "source": x["selected_goal_rc_source"],
                   "prod_outcome": x["outcome"]} for x in r["rows"]]}
        for r in runs
    ], ensure_ascii=False))


if __name__ == "__main__":
    main()
