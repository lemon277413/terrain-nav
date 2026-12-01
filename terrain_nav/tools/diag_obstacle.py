"""Read-only diagnostic for the obstacle freeze (CLAUDE.md §6.1).

Instruments three seams WITHOUT changing source behaviour:
  - SafetyFSM.update       -> state transitions and their Health inputs
  - PathFollower.compute   -> the exact veto reason, cross-track, free run
  - pipeline._make_plan    -> plan success/length

Run:
    python -m terrain_nav.tools.diag_obstacle --scene obstacle --steps 120
"""

from __future__ import annotations

import argparse
import collections
import os

os.environ.setdefault("MUJOCO_GL", "glfw")

import numpy as np  # noqa: E402

from terrain_nav.adapters.sim_mujoco.controller import reset_for_policy  # noqa: E402
from terrain_nav.adapters.sim_mujoco.model import DepthCamera  # noqa: E402
from terrain_nav.adapters.sim_mujoco.scenarios import compile_scene  # noqa: E402
from terrain_nav.core.perception.depth import backproject, body_to_world, optical_to_body  # noqa: E402
from terrain_nav.core.pipeline import NavigationPipeline  # noqa: E402
from terrain_nav.core.planning.footprint import FootprintSpec  # noqa: E402
from terrain_nav.sim.run_sim import CAMERA_T, PIPE_CFG, robot_pose  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default="obstacle")
    ap.add_argument("--steps", type=int, default=120)
    args = ap.parse_args()

    model, data = compile_scene(args.scene)
    reset_for_policy(model, data)
    cam = DepthCamera(model, width=320, height=240)
    K = cam.intrinsics()
    pipe = NavigationPipeline(
        goal_xy=np.array([4.0, 0.0]),
        cfg=PIPE_CFG,
        footprint_spec=FootprintSpec(0.75, 0.40, 0.05, 0.10),
    )

    transitions: collections.Counter = collections.Counter()
    fsm_health: list[dict] = []
    veto: collections.Counter = collections.Counter()
    follow_rows: list[dict] = []
    plan_rows: list[dict] = []
    cmds: list[float] = []

    orig_update = pipe.fsm.update
    orig_compute = pipe.follower.compute
    orig_plan = pipe._make_plan

    def update(health, dt):
        before = pipe.fsm.state
        out = orig_update(health, dt)
        if out != before:
            transitions[(before.value, out.value)] += 1
            fsm_health.append(
                dict(
                    t=len(fsm_health),
                    frm=before.value,
                    to=out.value,
                    free_path=bool(health.free_path_available),
                    braking=bool(health.braking_ok),
                    footprint=bool(health.footprint_clear),
                    frontier=bool(health.frontier_available),
                    unknown=round(float(health.unknown_ratio_ahead), 2),
                    cross=round(float(health.cross_track), 2),
                )
            )
        return out

    def compute(plan, pose, free, origin, res, **kw):
        res_obj, cmd = orig_compute(plan, pose, free, origin, res, **kw)
        follow_rows.append(
            dict(
                reason=res_obj.reason,
                abort=res_obj.abort,
                reached=res_obj.reached_goal,
                cross=round(float(res_obj.cross_track), 3),
                dist=round(float(res_obj.distance_to_goal), 3),
                free_ahead=round(float(res_obj.free_ahead), 3),
                vx=round(float(res_obj.vx), 3),
                got_cmd=cmd is not None,
            )
        )
        veto[res_obj.reason or ("ok" if cmd is not None else "none")] += 1
        if cmd is not None:
            cmds.append(float(cmd.vx))
        return res_obj, cmd

    def make_plan(now_ns, start_xy, cost, target_world=None):
        p = orig_plan(now_ns, start_xy, cost, target_world)
        plan_rows.append(dict(ok=p is not None, n=0 if p is None else len(p.waypoints)))
        return p

    pipe.fsm.update = update
    pipe.follower.compute = compute
    pipe._make_plan = make_plan

    poses = []
    for step in range(args.steps):
        pose = robot_pose(data)
        depth = cam.render_depth(data)
        pts_opt = backproject(depth, K, min_range=0.25, max_range=5.0)
        pts_world = (
            body_to_world(optical_to_body(pts_opt, CAMERA_T), pose, height=float(data.qpos[2]))
            if len(pts_opt)
            else np.zeros((0, 3))
        )
        pipe.tick(step * 20_000_000, pose, pts_world, dt=0.02, ground_z=float(data.qpos[2]) - 0.39)
        poses.append(pose.copy())
        if pipe.fsm.state.value == "navigate":
            # keep the robot still: this is a diagnostic, not a run
            pass

    print(f"=== scene={args.scene} steps={args.steps} ===")
    print("final pose:", np.round(poses[-1], 4))
    print("\n-- FSM transitions (from -> to : count) --")
    for k, v in transitions.most_common():
        print(f"  {k[0]:>12s} -> {k[1]:<12s} {v}")
    print("\n-- last 6 transitions with Health --")
    for row in fsm_health[-6:]:
        print("  ", row)
    print("\n-- PathFollower veto reasons --")
    for k, v in veto.most_common():
        print(f"  {k!r:<32s} {v}")
    print("\n-- follow rows (first 8 / last 4) --")
    for row in follow_rows[:8] + follow_rows[-4:]:
        print("  ", row)
    print("\n-- _make_plan calls --")
    ok = sum(1 for r in plan_rows if r["ok"])
    print(f"  calls={len(plan_rows)} ok={ok} fail={len(plan_rows) - ok}")
    if plan_rows:
        print("  lengths:", collections.Counter(r["n"] for r in plan_rows).most_common(6))
    print("\n-- commands issued --")
    print(f"  count={len(cmds)}  first={cmds[:5]}  mean_vx={np.mean(cmds) if cmds else 0:.3f}")
    cam.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
