"""Live (robot actually moves) instrumented run -- same loop as run_sim.run().

Answers "what is the FIRST blocking point now?" without changing source behaviour.

Run:
    python -m terrain_nav.tools.diag_live --scene obstacle --steps 200
"""

from __future__ import annotations

import argparse
import collections
import os

os.environ.setdefault("MUJOCO_GL", "glfw")

import numpy as np  # noqa: E402

from terrain_nav.adapters.sim_mujoco.controller import PolicyController, reset_for_policy  # noqa: E402
from terrain_nav.adapters.sim_mujoco.model import DepthCamera  # noqa: E402
from terrain_nav.adapters.sim_mujoco.scenarios import compile_scene  # noqa: E402
from terrain_nav.core.perception.depth import backproject, body_to_world, optical_to_body  # noqa: E402
from terrain_nav.core.pipeline import NavigationPipeline  # noqa: E402
from terrain_nav.core.planning.footprint import FootprintSpec  # noqa: E402
from terrain_nav.sim.run_sim import CAMERA_T, PIPE_CFG, robot_pose  # noqa: E402


def _time_it(fn) -> float:
    import time as _t

    t0 = _t.perf_counter()
    fn()
    return round(_t.perf_counter() - t0, 4)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default="obstacle")
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--goal", type=float, nargs=2, default=(4.0, 0.0))
    args = ap.parse_args()

    model, data = compile_scene(args.scene)
    reset_for_policy(model, data)
    controller = PolicyController(model, data)
    cam = DepthCamera(model, width=320, height=240)
    K = cam.intrinsics()
    pipe = NavigationPipeline(
        goal_xy=np.array(args.goal, float),
        cfg=PIPE_CFG,
        footprint_spec=FootprintSpec(0.75, 0.40, 0.05, 0.10),
    )

    veto = collections.Counter()
    plans: collections.Counter = collections.Counter()
    rows: list[dict] = []
    transitions: collections.Counter = collections.Counter()
    first_none = None

    orig_update, orig_compute, orig_plan = pipe.fsm.update, pipe.follower.compute, pipe._make_plan

    def update(health, dt):
        before = pipe.fsm.state
        out = orig_update(health, dt)
        if out != before:
            transitions[(before.value, out.value)] += 1
        return out

    def compute(plan, pose, free, origin, res, **kw):
        res_obj, cmd = orig_compute(plan, pose, free, origin, res, **kw)
        veto[res_obj.reason or ("ok" if cmd is not None else "none")] += 1
        rows.append(
            dict(
                reason=res_obj.reason,
                cross=round(float(res_obj.cross_track), 3),
                dist=round(float(res_obj.distance_to_goal), 3),
                free_ahead=round(float(res_obj.free_ahead), 3),
                aborted=bool(res_obj.abort),
                cmd=None if cmd is None else round(float(cmd.vx), 3),
            )
        )
        return res_obj, cmd

    fail_detail: list[dict] = []

    plan_times: list[float] = []

    def make_plan(now_ns, start_xy, cost, target_world=None):
        import time as _t

        _t0 = _t.perf_counter()
        p = orig_plan(now_ns, start_xy, cost, target_world)
        plan_times.append(_t.perf_counter() - _t0)
        plans[("ok" if p is not None else "fail", 0 if p is None else len(p.waypoints))] += 1
        if p is None and len(fail_detail) < 2:
            from scipy.ndimage import label

            start_rc = pipe._world_to_elev_rc(start_xy)[0]
            goal_rc = pipe._world_to_elev_rc(
                np.asarray(target_world, float) if target_world is not None else pipe.goal
            )[0]
            finite = np.isfinite(cost)
            four = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], bool)
            lab, _ = label(finite, structure=four)
            sid = lab[tuple(start_rc)]
            gr, gc = int(goal_rc[0]), int(goal_rc[1])
            in_b = 0 <= gr < cost.shape[0] and 0 <= gc < cost.shape[1]
            # replicate the retargeting inside _make_plan (4-connected component)
            comp = lab == sid
            rr, cc = np.nonzero(comp)
            d2 = (rr - gr) ** 2 + (cc - gc) ** 2
            k = int(np.argmin(d2))
            chosen = (int(rr[k]), int(cc[k]))
            from terrain_nav.core.planning.astar import astar as _astar
            fail_detail.append(
                dict(
                    start=tuple(int(v) for v in start_rc),
                    start_finite=bool(np.isfinite(cost[tuple(start_rc)])),
                    goal=(gr, gc),
                    goal_in_bounds=in_b,
                    goal_finite=bool(in_b and np.isfinite(cost[gr, gc])),
                    comp_cells=int((lab == sid).sum()),
                    retarget=chosen,
                    retarget_in_start_component=bool(lab[chosen] == sid),
                    astar_to_retarget=(
                        "ok"
                        if _astar(cost, tuple(int(v) for v in start_rc), chosen) is not None
                        else "fail"
                    ),
                    astar_slow=(
                        "ok"
                        if _astar(cost, tuple(int(v) for v in start_rc), chosen, timeout_s=5.0)
                        is not None
                        else "fail"
                    ),
                    reduced_horizon=(
                        "ok"
                        if pipe._plan_reduced_horizon(cost, start_rc, np.array(chosen)) is not None
                        else "fail"
                    ),
                    full_time_s=_time_it(
                        lambda: _astar(
                            cost, tuple(int(v) for v in start_rc), chosen, timeout_s=30.0
                        )
                    ),
                    w4=(
                        "ok"
                        if _astar(cost, tuple(int(v) for v in start_rc), chosen, weight=4.0)
                        is not None
                        else "fail"
                    ),
                    w8=(
                        "ok"
                        if _astar(cost, tuple(int(v) for v in start_rc), chosen, weight=8.0)
                        is not None
                        else "fail"
                    ),
                    w16=(
                        "ok"
                        if _astar(cost, tuple(int(v) for v in start_rc), chosen, weight=16.0)
                        is not None
                        else "fail"
                    ),
                )
            )
        return p

    pipe.fsm.update = update
    pipe.follower.compute = compute
    pipe._make_plan = make_plan

    for step in range(args.steps):
        pose = robot_pose(data)
        depth = cam.render_depth(data)
        pts_opt = backproject(depth, K, min_range=0.25, max_range=5.0)
        pts_world = (
            body_to_world(optical_to_body(pts_opt, CAMERA_T), pose, height=float(data.qpos[2]))
            if len(pts_opt)
            else np.zeros((0, 3))
        )
        out = pipe.tick(step * 20_000_000, pose, pts_world, dt=0.02, ground_z=float(data.qpos[2]) - 0.39)

        if out.command is not None:
            controller.set_command(out.command.vx, out.command.vy, out.command.wz)
        else:
            controller.set_command(0.0, 0.0, 0.0)
            if first_none is None:
                first_none = dict(step=step, state=out.state.value, pose=np.round(pose, 3), reason=out.reason)

        if np.linalg.norm(np.array(args.goal) - pose[:2]) < 0.25:
            print(f"REACHED at step {step}")
            break
        controller.step()

    print(f"=== scene={args.scene} steps={step + 1} final_pose={np.round(robot_pose(data), 3)} ===")
    print("transitions:", dict(transitions))
    print("first command=None:", first_none)
    print("plan calls:", dict(plans))
    if plan_times:
        t = np.asarray(plan_times) * 1000.0
        print(
            f"plan latency ms: p50={np.percentile(t, 50):.1f} "
            f"p95={np.percentile(t, 95):.1f} max={t.max():.1f} n={len(t)}"
        )
    print("\n-- first plan failures --")
    for d in fail_detail:
        print("  ", d)
    print("veto reasons:", dict(veto))
    print("\n-- last 12 follower rows --")
    for r in rows[-12:]:
        print("  ", r)
    cam.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
