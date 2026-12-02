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

from terrain_nav.adapters.sim_mujoco.controller import (  # noqa: E402
    PolicyController,
    quat_to_matrix,
    reset_for_policy,
)
from terrain_nav.adapters.sim_mujoco.model import DepthCamera  # noqa: E402
from terrain_nav.adapters.sim_mujoco.scenarios import SceneParams, compile_scene  # noqa: E402
from terrain_nav.core.perception.depth import backproject, body_to_world, optical_to_body  # noqa: E402
from terrain_nav.core.pipeline import NavigationPipeline  # noqa: E402
from terrain_nav.core.planning.footprint import FootprintSpec  # noqa: E402
from terrain_nav.sim.run_sim import CAMERA_T, PIPE_CFG, robot_pose  # noqa: E402


def _lsq_slope_deg(hf: np.ndarray, r: int, c: int, n: int, res: float) -> float:
    """Production-equivalent nxn least-squares plane fit slope at (r, c)."""
    half = n // 2
    if r - half < 0 or c - half < 0 or r + half + 1 > hf.shape[0] or c + half + 1 > hf.shape[1]:
        return float("nan")
    patch = hf[r - half: r + half + 1, c - half: c + half + 1]
    if not np.all(np.isfinite(patch)):
        return float("nan")
    idx = np.arange(-half, half + 1, dtype=float)
    dxk = np.tile(idx[None, :], (n, 1))
    dyk = np.tile(idx[:, None], (1, n))
    den = n * float(np.sum(idx ** 2))
    gx = float((dxk * patch).sum()) / den
    gy = float((dyk * patch).sum()) / den
    return float(np.degrees(np.arctan(np.hypot(gx / res, gy / res))))


def _profile_metrics(h: np.ndarray, r: int, c: int, n: int = 9) -> tuple[float, float, int]:
    """Linear-fit RMS residual, max adjacent jump, riser count along +x."""
    half = n // 2
    vals = []
    for i in range(-half, half + 1):
        rr = r + i
        if not (0 <= rr < h.shape[0]):
            return float("nan"), float("nan"), 0
        vals.append(h[rr, c])
    v = np.asarray(vals, float)
    if not np.all(np.isfinite(v)):
        return float("nan"), float("nan"), 0
    x = np.arange(n, dtype=float)
    coef = np.polyfit(x, v, 1)
    resid = float(np.sqrt(np.mean((v - np.polyval(coef, x)) ** 2)))
    d = np.abs(np.diff(v))
    return resid, float(d.max()), int((d >= 0.05).sum())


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
    ap.add_argument("--trace", type=int, default=0, help="print a state row every N steps")
    ap.add_argument("--explain-start", action="store_true", help="explain the robot cell at the end")
    ap.add_argument(
        "--force-cmd",
        type=float,
        default=None,
        help="override the pipeline command with this constant vx (capability experiment)",
    )
    ap.add_argument("--start-x", type=float, default=0.0, help="initial robot x for a capability probe")
    ap.add_argument(
        "--hold-heading",
        action="store_true",
        help="with --force-cmd, add a yaw-hold term so the probe does not drift off the feature",
    )
    ap.add_argument("--slope-deg", type=float, default=None, help="override the scene slope angle")
    ap.add_argument("--stair-rise", type=float, default=None, help="override the stair riser height")
    ap.add_argument("--stair-width", type=float, default=None, help="override the stair width")
    ap.add_argument("--dump-x", type=float, nargs=2, default=None, help="dump the cell row at y=0 over this x range")
    ap.add_argument("--explain-free-run", action="store_true", help="explain the first blocked cell along the heading")
    args = ap.parse_args()

    overrides = {}
    if args.slope_deg is not None:
        overrides["slope_deg"] = args.slope_deg
    if args.stair_rise is not None:
        overrides["stair_rise"] = args.stair_rise
    if args.stair_width is not None:
        overrides["stair_width"] = args.stair_width
    scene_params = SceneParams(**overrides) if overrides else None
    model, data = compile_scene(args.scene, scene_params)
    reset_for_policy(model, data, xy=(args.start_x, 0.0))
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

    xs: list[float] = []
    zs: list[float] = []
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

        if args.force_cmd is not None:
            wz_hold = 0.0
            if args.hold_heading:
                yaw_now = float(robot_pose(data)[2])
                wz_hold = float(np.clip(-2.0 * yaw_now, -0.9, 0.9))
            controller.set_command(args.force_cmd, 0.0, wz_hold)
        elif out.command is not None:
            controller.set_command(out.command.vx, out.command.vy, out.command.wz)
        else:
            controller.set_command(0.0, 0.0, 0.0)
            if first_none is None:
                first_none = dict(step=step, state=out.state.value, pose=np.round(pose, 3), reason=out.reason)

        if np.linalg.norm(np.array(args.goal) - pose[:2]) < 0.25:
            print(f"REACHED at step {step}")
            break
        controller.step()
        xs.append(float(data.qpos[0]))
        zs.append(float(data.qpos[2]))

        if args.trace and step % args.trace == 0:
            R = quat_to_matrix(np.asarray(data.qpos[3:7], float))
            pitch = float(np.degrees(np.arctan2(-R[2, 0], np.hypot(R[2, 1], R[2, 2]))))
            n = min(args.trace, len(xs) - 1)
            v_meas = (xs[-1] - xs[-1 - n]) / (n * 0.02) if n > 0 else 0.0
            sent = args.force_cmd if args.force_cmd is not None else (
                None if out.command is None else round(out.command.vx, 2)
            )
            wz = None if out.command is None else round(float(out.command.wz), 2)
            print(
                f"  t={step:4d} x={data.qpos[0]:+.2f} y={data.qpos[1]:+.2f} z={data.qpos[2]:.3f} "
                f"yaw={np.degrees(robot_pose(data)[2]):+4.0f} pitch={pitch:+5.1f} "
                f"v_meas={v_meas:+.2f} cmd={sent} wz={wz} "
                f"state={out.state.value}"
            )
            if out.plan is not None:
                print(f"        plan wps[:4]={np.round(out.plan.waypoints[:4, :2], 2).tolist()}")

    print(f"=== scene={args.scene} steps={step + 1} final_pose={np.round(robot_pose(data), 3)} ===")
    if xs:
        print(f"max_x={max(xs):+.3f}  max_z={max(zs):+.3f}  final_z={zs[-1]:+.3f}")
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

    if args.explain_free_run:
        now = step * 20_000_000
        pose = robot_pose(data)
        res = pipe.trav.compute(pipe.elev, now)
        map_cost, blocked_clear = pipe._apply_clearance_to_cost(res.cost, return_blocked=True)
        cost, free = pipe._apply_support(map_cost, res.lethal, blocked_clear, pose)
        clr = pipe._clearance
        xs_e = pipe.elev.origin[0] + (np.arange(pipe.elev.dims[0]) + 0.5) * pipe.elev.params.resolution
        ys_e = pipe.elev.origin[1] + (np.arange(pipe.elev.dims[1]) + 0.5) * pipe.elev.params.resolution
        ix = np.clip(np.floor((xs_e - pipe.occ.origin[0]) / pipe.occ.resolution).astype(int), 0, pipe.occ.dims[0] - 1)
        iy = np.clip(np.floor((ys_e - pipe.occ.origin[1]) / pipe.occ.resolution).astype(int), 0, pipe.occ.dims[1] - 1)
        clr_e = clr[np.ix_(ix, iy)]
        yaw = float(pose[2])
        print("\n-- free run along heading --")
        d = 0.0
        while d < 4.0:
            p = pose[:2] + d * np.array([np.cos(yaw), np.sin(yaw)])
            r = int(np.floor((p[0] - pipe.elev.origin[0]) / pipe.elev.params.resolution))
            c = int(np.floor((p[1] - pipe.elev.origin[1]) / pipe.elev.params.resolution))
            if not (0 <= r < pipe.elev.dims[0] and 0 <= c < pipe.elev.dims[1]):
                print(f"  d={d:.2f} OUT OF BOUNDS")
                break
            if not free[r, c]:
                # production-equivalent multi-scale fit on the same filtered surface
                from scipy.ndimage import median_filter

                hf, _ = pipe.elev._filled()
                hf = median_filter(hf, size=5, mode="nearest")
                res_e = pipe.elev.params.resolution
                s3 = _lsq_slope_deg(hf, r, c, 3, res_e)
                s5 = _lsq_slope_deg(hf, r, c, 5, res_e)
                s7 = _lsq_slope_deg(hf, r, c, 7, res_e)
                print(
                    f"  first blocked d={d:.2f} rc=({r},{c}) cost={cost[r, c]:.2f} "
                    f"free={bool(free[r, c])} lethal={bool(res.lethal[r, c])} "
                    f"clearance={clr_e[r, c]:.2f} known={bool(pipe.elev.known_mask(now)[r, c])} "
                    f"h={pipe.elev.h[r, c]:+.3f} slope={res.slope_deg[r, c]:.1f} "
                    f"rise={res.step_rise[r, c]:.3f} drop={res.step_drop[r, c]:.3f} "
                    f"rough={res.roughness[r, c]:.3f} "
                    f"slope3={s3:.1f} slope5={s5:.1f} slope7={s7:.1f}"
                )
                raw_h, ok_raw = pipe.elev._filled()
                rr_m, jj_m, nn_m = _profile_metrics(raw_h, r, c)
                print(
                    f"  structure profile (raw filled, +x, n=9): resid={rr_m:.4f} "
                    f"max_jump={jj_m:.3f} risers={nn_m}"
                )
                print("  structure across the staircase (raw profile, y=0.5):")
                for xx in np.arange(1.4, 3.41, 0.2):
                    r_, c_ = pipe._world_to_elev_rc(np.array([[xx, 0.5]]))[0]
                    a, b, k = _profile_metrics(raw_h, int(r_), int(c_))
                    print(f"    x={xx:+.1f} resid={a:.4f} max_jump={b:.3f} risers={k}")
                print("  coarse slope across the staircase (y=0.5, x=1.4..3.4):")
                for xx in np.arange(1.4, 3.41, 0.2):
                    rr_, cc_ = pipe._world_to_elev_rc(np.array([[xx, 0.5]]))[0]
                    print(
                        f"    x={xx:+.1f} slope3={_lsq_slope_deg(hf, int(rr_), int(cc_), 3, res_e):5.1f} "
                        f"slope7={_lsq_slope_deg(hf, int(rr_), int(cc_), 7, res_e):5.1f}"
                    )
                break
            d += 0.05
        else:
            print("  no block within 4 m")

    if args.dump_x is not None:
        now = step * 20_000_000
        res = pipe.trav.compute(pipe.elev, now)
        x0, x1 = args.dump_x
        print("\n-- row at y=0 --")
        print("     x    cost  free lethal  slope  rise  drop  known   h")
        x = x0
        while x <= x1 + 1e-9:
            r, c = pipe._world_to_elev_rc(np.array([[x, 0.0]]))[0]
            r, c = int(r), int(c)
            print(
                f"  {x:+.2f} {res.cost[r, c]:6.2f}  {int(res.free[r, c])}   "
                f"{int(res.lethal[r, c])}   {res.slope_deg[r, c]:5.1f} {res.step_rise[r, c]:5.3f} "
                f"{res.step_drop[r, c]:5.3f}  {int(pipe.elev.known_mask(now)[r, c])}  {pipe.elev.h[r, c]:+.3f}"
            )
            x += 0.10

    if args.explain_start:
        now = step * 20_000_000
        res = pipe.trav.compute(pipe.elev, now)
        clr = pipe._clearance_map()
        pose = robot_pose(data)
        rc = pipe._world_to_elev_rc(pose[:2])[0]
        r, c = int(rc[0]), int(rc[1])
        # same elevation -> occupancy index mapping as _apply_clearance_to_cost
        xs_e = pipe.elev.origin[0] + (np.arange(pipe.elev.dims[0]) + 0.5) * pipe.elev.params.resolution
        ys_e = pipe.elev.origin[1] + (np.arange(pipe.elev.dims[1]) + 0.5) * pipe.elev.params.resolution
        ix = np.clip(np.floor((xs_e - pipe.occ.origin[0]) / pipe.occ.resolution).astype(int), 0, pipe.occ.dims[0] - 1)
        iy = np.clip(np.floor((ys_e - pipe.occ.origin[1]) / pipe.occ.resolution).astype(int), 0, pipe.occ.dims[1] - 1)
        clr_e = clr[np.ix_(ix, iy)]
        print("\n-- robot cell explanation --")
        print(f"  pose={np.round(pose, 3)} rc=({r},{c})")
        print(
            f"  cost={res.cost[r, c]:.2f} free={bool(res.free[r, c])} lethal={bool(res.lethal[r, c])} "
            f"clearance={clr_e[r, c]:.2f}"
        )
        print(
            f"  slope={res.slope_deg[r, c]:.1f} deg rise={res.step_rise[r, c]:.3f} "
            f"drop={res.step_drop[r, c]:.3f} rough={res.roughness[r, c]:.3f}"
        )
        h_fill, hits_f, last_f, var_f, ok_f = pipe.elev._fill()
        age = (now - last_f[r, c]) / 1e9
        known = pipe.elev.known_mask(now)
        print(
            f"  elev hits={int(hits_f[r, c])} age={age:.2f} s (fresh_max={pipe.elev.params.fresh_max_s}) "
            f"var={var_f[r, c]:.4f} known={bool(known[r, c])} h={h_fill[r, c]:.3f}"
        )
        print("  neighbourhood (rows r-1..r+1, cols c-1..c+1)")
        for rr in range(max(0, r - 1), min(res.cost.shape[0], r + 2)):
            print(
                "   ",
                " ".join(
                    f"{res.cost[rr, cc]:5.2f}/{int(res.lethal[rr, cc])}"
                    for cc in range(max(0, c - 1), min(res.cost.shape[1], c + 2))
                ),
            )
    print("\n-- last 12 follower rows --")
    for r in rows[-12:]:
        print("  ", r)
    cam.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
