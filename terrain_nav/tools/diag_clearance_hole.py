"""Read-only: why does clearance filtering punch an isolated hole in the corridor?

Reproduces the obstacle freeze, then for every cell that is `free` in the
elevation/traversability layer but `inf` after `_apply_clearance_to_cost`,
prints the elevation state and the occupancy column that produced it.

Run:
    python -m terrain_nav.tools.diag_clearance_hole --scene obstacle --steps 60
"""

from __future__ import annotations

import argparse
import os

os.environ.setdefault("MUJOCO_GL", "glfw")

import numpy as np  # noqa: E402

from terrain_nav.adapters.sim_mujoco.controller import reset_for_policy  # noqa: E402
from terrain_nav.adapters.sim_mujoco.model import DepthCamera  # noqa: E402
from terrain_nav.adapters.sim_mujoco.scenarios import compile_scene  # noqa: E402
from terrain_nav.core.mapping.occupancy import sigmoid  # noqa: E402
from terrain_nav.core.perception.depth import backproject, body_to_world, optical_to_body  # noqa: E402
from terrain_nav.core.pipeline import NavigationPipeline  # noqa: E402
from terrain_nav.core.planning.footprint import FootprintSpec, ground_grid_from_elevation  # noqa: E402
from terrain_nav.sim.run_sim import CAMERA_T, PIPE_CFG, robot_pose  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default="obstacle")
    ap.add_argument("--steps", type=int, default=60)
    ap.add_argument("--show", type=int, default=6)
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

    now = 0
    pose = robot_pose(data)
    for step in range(args.steps):
        pose = robot_pose(data)
        depth = cam.render_depth(data)
        pts_opt = backproject(depth, K, min_range=0.25, max_range=5.0)
        pts_world = (
            body_to_world(optical_to_body(pts_opt, CAMERA_T), pose, height=float(data.qpos[2]))
            if len(pts_opt)
            else np.zeros((0, 3))
        )
        now = step * 20_000_000
        if step in (0, 5, 20, 60, args.steps - 1) and len(pts_world):
            print(
                f"  [step {step}] pts={len(pts_world)} "
                f"x={np.round(np.percentile(pts_world[:, 0], [5, 50, 95]), 2)} "
                f"z={np.round(np.percentile(pts_world[:, 2], [5, 50, 95]), 2)} "
                f"qpos_z={data.qpos[2]:.3f} ground_z={data.qpos[2] - 0.39:+.3f} "
                f"gate={pipe.elev.params.gate}"
            )
        pipe.tick(now, pose, pts_world, dt=0.02, ground_z=float(data.qpos[2]) - 0.39)

    e, occ = pipe.elev, pipe.occ
    result = pipe.trav.compute(e, now)
    cost = pipe._apply_clearance_to_cost(result.cost)
    ground = ground_grid_from_elevation(
        e.h, e.origin, e.params.resolution, occ.dims[:2], occ.origin, occ.resolution
    )

    holes = result.free & ~np.isfinite(cost)
    rc = np.argwhere(holes)
    print(f"=== scene={args.scene} steps={args.steps} pose={np.round(pose, 3)} ===")
    print(f"free={int(result.free.sum())}  holes(free but cost inf)={len(rc)}")
    if len(rc) > 0:
        raw_nan = np.isnan(e.h[holes])
        print(
            f"  of which raw h is NaN (known only via _fill gap inheritance): "
            f"{int(raw_nan.sum())} / {len(rc)}"
        )
        # Hypothesis: using the SAME filled surface as known_mask closes the holes.
        h_fill, ok_fill = e._filled()
        ground2 = ground_grid_from_elevation(
            np.where(ok_fill, h_fill, np.nan), e.origin, e.params.resolution,
            occ.dims[:2], occ.origin, occ.resolution,
        )
        clr2 = occ.clearance_above(ground2)
        nx, ny = e.dims
        xs_e = e.origin[0] + (np.arange(nx) + 0.5) * e.params.resolution
        ys_e = e.origin[1] + (np.arange(ny) + 0.5) * e.params.resolution
        ix_e = np.clip(np.floor((xs_e - occ.origin[0]) / occ.resolution).astype(int), 0, occ.dims[0] - 1)
        iy_e = np.clip(np.floor((ys_e - occ.origin[1]) / occ.resolution).astype(int), 0, occ.dims[1] - 1)
        clr_e = clr2[np.ix_(ix_e, iy_e)]
        holes2 = result.free & (~np.isfinite(clr_e) | (clr_e < 0.60))
        print(f"  after using filled height: holes={int(holes2.sum())}")

        from scipy.ndimage import label

        start_rc = tuple(int(v) for v in pipe._world_to_elev_rc(pose[:2])[0])
        cost2 = np.where(holes2, np.inf, result.cost).astype(np.float32)
        eight = np.ones((3, 3), bool)
        for name, c in (("current cost", cost), ("filled-height", cost2)):
            lab, _ = label(np.isfinite(c), structure=eight)
            lid = lab[start_rc]
            comp = lab == lid
            r_idx = np.nonzero(comp)[0]
            x_max = (
                e.origin[0] + (r_idx.max() + 0.5) * e.params.resolution if r_idx.size else float("nan")
            )
            print(
                f"    {name}: component={int(comp.sum())} cells, "
                f"start={start_rc}, max_x={x_max:+.2f} m"
            )
    if len(rc) == 0:
        cam.close()
        return 0

    # robot cell, for distance ordering
    rrc = pipe._world_to_elev_rc(pose[:2])[0]
    d = np.hypot(rc[:, 0] - rrc[0], rc[:, 1] - rrc[1])
    order = np.argsort(d)[: args.show]

    # +x is the ROW axis (origin is [-2,-3]); +y is the column axis.
    rr, cc0 = int(pipe._world_to_elev_rc(pose[:2])[0][0]), int(pipe._world_to_elev_rc(pose[:2])[0][1])
    r1 = min(rr + 60, cost.shape[0])
    row = "".join(
        "." if np.isfinite(cost[r, cc0]) else ("X" if result.free[r, cc0] else "#")
        for r in range(rr, r1)
    )
    known = e.known_mask(now)
    row2 = "".join(
        "U" if not known[r, cc0] else ("L" if result.lethal[r, cc0] else ".")
        for r in range(rr, r1)
    )
    print("\n-- along +x from robot (row axis, col fixed) --")
    print(f"  cost  {row}")
    print(f"  known {row2}   (U=unknown  L=lethal  .=known&free)")
    print(f"  rows {rr}..{r1-1}, col {cc0}")
    print(f"  elev origin={e.origin} dims={e.dims} res={e.params.resolution}")
    print(f"  raw hits: {e.hits[rr:rr + 40, cc0].tolist()}")
    print(f"  raw h   : {np.round(e.h[rr:rr + 40, cc0], 2).tolist()}")

    print(
        f"  cfg: seed_length={pipe.cfg.seed_length} seed_halfwidth={pipe.cfg.seed_halfwidth} "
        f"seed_radius={pipe.cfg.seed_radius} min_hits={e.params.min_hits}"
    )
    before = e.hits[rr:rr + 20, cc0].copy()
    pipe._seed_under_robot(pose, float(data.qpos[2]) - 0.39, now)
    print(f"  seed hits before: {before.tolist()}")
    print(f"  seed hits after : {e.hits[rr:rr + 20, cc0].tolist()}")

    # Hypothesis: the seeding bbox is sized by seed_radius only, so seed_length
    # (0.95 m) is never reached. Simulate a bbox sized by max(radius, length).
    reach = max(pipe.cfg.seed_radius, pipe.cfg.seed_length)
    i0 = max(0, int(np.floor((pose[0] - reach - e.origin[0]) / e.params.resolution)))
    i1 = min(e.dims[0], int(np.ceil((pose[0] + reach - e.origin[0]) / e.params.resolution)) + 1)
    j0 = max(0, int(np.floor((pose[1] - reach - e.origin[1]) / e.params.resolution)))
    j1 = min(e.dims[1], int(np.ceil((pose[1] + reach - e.origin[1]) / e.params.resolution)) + 1)
    xs = e.origin[0] + (np.arange(i0, i1) + 0.5) * e.params.resolution
    ys = e.origin[1] + (np.arange(j0, j1) + 0.5) * e.params.resolution
    Xg, Yg = np.meshgrid(xs, ys, indexing="ij")
    dxg, dyg = Xg - pose[0], Yg - pose[1]
    fwd_x = dxg * np.cos(pose[2]) + dyg * np.sin(pose[2])
    lat_x = -dxg * np.sin(pose[2]) + dyg * np.cos(pose[2])
    inside_x = (dxg * dxg + dyg * dyg <= pipe.cfg.seed_radius ** 2) | (
        (fwd_x >= 0.0) & (fwd_x <= pipe.cfg.seed_length) & (np.abs(lat_x) <= pipe.cfg.seed_halfwidth)
    )
    todo = inside_x & (e.hits[i0:i1, j0:j1] < e.params.min_hits)
    gz = float(data.qpos[2]) - 0.39
    e.h[i0:i1, j0:j1][todo] = gz
    e.var[i0:i1, j0:j1][todo] = e.params.var_min
    e.hits[i0:i1, j0:j1][todo] = e.params.min_hits
    e.last_update_ns[i0:i1, j0:j1][todo] = now
    e._initialised[i0:i1, j0:j1][todo] = True
    print(f"  with bbox sized by max(radius,length): seeded {int(todo.sum())} cells")
    print(f"  hits after corrected seed: {e.hits[rr:rr + 20, cc0].tolist()}")

    result3 = pipe.trav.compute(e, now)
    ground3 = ground_grid_from_elevation(
        e.h, e.origin, e.params.resolution, occ.dims[:2], occ.origin, occ.resolution
    )
    clr3 = occ.clearance_above(ground3)
    clr3_e = clr3[np.ix_(ix_e, iy_e)]
    cost3 = np.where(
        np.isfinite(clr3_e) & (clr3_e >= 0.60), result3.cost, np.inf
    ).astype(np.float32)
    from scipy.ndimage import label
    lab3, _ = label(np.isfinite(cost3), structure=np.ones((3, 3), bool))
    comp3 = lab3 == lab3[rr, cc0]
    r3 = np.nonzero(comp3)[0]
    print(
        f"  corrected: component={int(comp3.sum())} cells, "
        f"max_x={e.origin[0] + (r3.max() + 0.5) * e.params.resolution:+.2f} m"
    )

    print("\n-- holes nearest to robot --")
    print("  rc      world_xy        d(m)  h(m)  hits var   ground  clr   maxp_above  n_occ_above")
    for k in order:
        i, j = rc[k]
        r, c = rc[k]
        # same index mapping as _apply_clearance_to_cost
        xs = e.origin[0] + (r + 0.5) * e.params.resolution
        ys = e.origin[1] + (c + 0.5) * e.params.resolution
        ox = int(np.floor((xs - occ.origin[0]) / occ.resolution))
        oy = int(np.floor((ys - occ.origin[1]) / occ.resolution))
        ox = min(max(ox, 0), occ.dims[0] - 1)
        oy = min(max(oy, 0), occ.dims[1] - 1)

        g = float(ground[ox, oy])
        clr = float(pipe._clearance[ox, oy]) if pipe._clearance is not None else float("nan")
        p = sigmoid(occ.logodds[ox, oy, :])
        ig = int(np.floor((g - occ.origin[2]) / occ.resolution)) if np.isfinite(g) else -1
        above = p[ig + 2:] if ig >= 0 else np.array([])
        n_occ = int((above > 0.5).sum())
        maxp = float(above.max()) if above.size else float("nan")
        print(
            f"  ({r:3d},{c:3d}) ({xs:+.3f},{ys:+.3f}) {d[k]*e.params.resolution:4.2f}"
            f"  {e.h[r,c]:+.3f} {int(e.hits[r,c]):3d} {e.var[r,c]:.4f}"
            f"  {g:+.3f}  {clr:.3f}  {maxp:.3f}  {n_occ:3d}"
        )
        if k == order[0]:
            nz = np.nonzero(p > 0.5)[0]
            if nz.size:
                zs = occ.origin[2] + (nz + 0.5) * occ.resolution
                print("    occupied voxels at z:", np.round(zs, 2), " p:", np.round(p[nz], 2))
            else:
                print("    no occupied voxel in this column (clearance should be max_height)")

    cam.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
