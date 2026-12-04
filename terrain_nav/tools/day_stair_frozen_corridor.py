"""Measure a stair corridor offline, without supplying any controller commands."""

import argparse
import copy
import json
from pathlib import Path
from unittest.mock import patch

import numpy as np

from terrain_nav.adapters.sim_mujoco.scenarios import SceneParams,compile_scene
from terrain_nav.adapters.sim_mujoco.controller import quat_to_matrix
from terrain_nav.core import pipeline as pipeline_module
from terrain_nav.core.mapping.traversability import Traversability
from terrain_nav.core.perception.depth import body_to_world
from terrain_nav.core.pipeline import NavigationPipeline
from terrain_nav.core.planning.footprint import FootprintSpec
from terrain_nav.sim import run_sim
from terrain_nav.tools.probe_attitude_replay import capture


def plan_snapshot(pipe, now, pose, cost):
    """Run a fresh offline query, excluding the normal wall-clock cutoff."""
    events = []
    previous_sink = pipe._diagnostic_sink
    astar = pipeline_module.astar

    def offline_astar(*args, **kwargs):
        kwargs["timeout_s"] = 2.0
        return astar(*args, **kwargs)

    try:
        pipe._diagnostic_sink = events.append
        with patch.object(pipeline_module, "astar", offline_astar):
            plan = pipe._make_plan(now, pose[:2], cost)
    finally:
        pipe._diagnostic_sink = previous_sink
    event = next((row for row in reversed(events) if row["event"] == "plan"), None)
    if plan is None:
        return {"found": False, "event": event}
    xy = plan.waypoints[:, :2]
    arclength = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    preview = xy[arclength <= 0.8, 1]
    preview_y = np.r_[preview, np.interp(min(0.8, arclength[-1]), arclength, xy[:, 1])]
    sweep = pipe.footprint.sweep_free(
        pipe._clearance, pipe._world_to_occ_rc(xy), pipe._path_yaws(xy), height=0.60
    )
    return {"found": True, "event": event, "goal": xy[-1].tolist(), "path": xy.tolist(),
            "max_abs_y_first_08m": float(np.max(np.abs(preview_y))), "footprint_ok": bool(sweep)}


def inspect(pose,pipe,f,free,blocked):
    xs=np.arange(1.275,2.08,.05)
    rc=tuple(pipe.elev.world_to_cell(np.c_[xs,np.zeros_like(xs)]).T)
    blocked_center=[]
    for i,x in enumerate(xs):
        if free[rc][i]: continue
        slope=f.slope_deg[rc][i]
        blocked_center.append(dict(x=float(x),lethal=bool(f.lethal[rc][i]),clearance_blocked=bool(blocked[rc][i]),slope=float(slope) if np.isfinite(slope) else None))
    first=None
    for x in np.linspace(float(pose[0]),2.075,round((2.075-float(pose[0]))/.01)+1):
        e=tuple(pipe._world_to_elev_rc([[x,0]])[0])
        o=tuple(pipe._world_to_occ_rc([[x,0]])[0])
        if not free[e] or not pipe.footprint.is_free(pipe._clearance,o,0.,height=.60):
            values,inside=pipe.footprint._lookup(pipe._clearance,pipe.footprint.cells(o,0.))
            first=dict(x=float(x),center_free=bool(free[e]),center_lethal=bool(f.lethal[e]),
                       center_clearance_blocked=bool(blocked[e]),unknown=int((inside&~np.isfinite(values)).sum()),
                       low=int((np.isfinite(values)&(values<.60)).sum()))
            break
    return dict(blocked_center=blocked_center,first_straight_footprint_failure=first)
def replay(frames, params, full, with_plans=False):
    p=NavigationPipeline(goal_xy=np.array([4.,0.]),cfg=run_sim.PIPE_CFG,
                         footprint_spec=FootprintSpec(.75,.4,.05,.10))
    idx=np.indices(p.elev.dims)
    xy=np.stack(idx,axis=-1)*p.elev.params.resolution+p.elev.origin+.5*p.elev.params.resolution
    x,y=xy[...,0],xy[...,1]
    stair=np.clip(np.floor((x-params.start_x)/params.stair_tread)+1,0,params.stair_count)
    geometry=np.where((abs(y)<params.stair_width/2)&(x<params.start_x+params.stair_count*params.stair_tread+params.stair_platform_length),stair*params.stair_rise,0.)
    truth_trav=Traversability(p.trav.params)
    rows={}
    for index,pose,qpos,cloud in frames:
        now=index*20_000_000
        ground=float(qpos[2])-.39
        p._seed_under_robot(pose,ground,now)
        if cloud is not None:
            world=cloud@quat_to_matrix(qpos[3:7]).T+qpos[:3] if full else body_to_world(cloud,pose,height=float(qpos[2]))
            p._update_maps(world,now,np.array([pose[0],pose[1],ground+.40]),ground)
        obs=p.trav.compute(p.elev,now)
        oracle=copy.copy(p.elev)
        oracle.h=np.where(np.isfinite(p.elev.h),geometry,np.nan).astype(p.elev.h.dtype)
        exact=truth_trav.compute(oracle,now)
        if index not in (20,24,34,77,79,81,90): continue
        p._clearance=p._clearance_map()
        branches={}
        for label,features in (("observed",obs),("exact_surface_same_support",exact)):
            # Keep the observed known mask and observed occupancy clearance.
            cost,blocks=p._apply_clearance_to_cost(np.where(p.elev.known_mask(now),features.cost,np.inf),return_blocked=True)
            final_cost,free=p._apply_support(cost,features.lethal,blocks,pose)
            branches[label]=inspect(pose,p,features,free,blocks)
            if with_plans:
                branches[label]["fresh_plan"] = plan_snapshot(p, now, pose, final_cost)
        rows[index]=dict(pose=pose.tolist(),**branches)
    return rows
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rise", type=float, default=0.05)
    parser.add_argument("--with-plans", action="store_true", help="requery planning on the frozen maps")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("use a new output path")
    params = SceneParams(stair_rise=args.rise)
    with patch.object(run_sim, "compile_scene", lambda scene: compile_scene(scene, params)):
        live, frames = capture(95, 1, "stairs")
    payload = {"live": live, "rise": args.rise,
               "yaw": replay(frames, params, False, args.with_plans),
               "full": replay(frames, params, True, args.with_plans)}
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(payload, stream, allow_nan=False)
    print(live)


if __name__ == "__main__":
    main()
