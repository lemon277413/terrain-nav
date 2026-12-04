"""Read-only separation gate for the staircase structure detector.

Compares the accepted metric set (2-D planarity residual + 1-D profile along the
local gradient, valid-mask aware) across:
  - a real 0.15/0.30 staircase (synthetic true shape)
  - a smooth 30 deg ramp
  - a rough 30 deg ramp
  - a stepped 30 deg ramp (0.10 rise / 0.17 tread)
  - the same staircase rotated 45 and 90 deg
and, with --live, at the real stairs-scene blocking cell.

No production code is touched. Run:
    python -m terrain_nav.tools.probe_staircase            # synthetic gate
    python -m terrain_nav.tools.probe_staircase --live      # + live stairs map
"""

from __future__ import annotations

import argparse
import os

os.environ.setdefault("MUJOCO_GL", "glfw")

import numpy as np  # noqa: E402

RES = 0.05
N = 160
TAN30 = float(np.tan(np.radians(30.0)))


def _metrics(h: np.ndarray, ok: np.ndarray, r: int, c: int, n: int = 13):
    """Return (resid, resid_norm, max_jump, n_risers, med_riser, med_tread_cells, ratio)."""
    # local gradient from a 3x3 fit on the raw surface
    rr0, rr1 = max(0, r - 1), min(h.shape[0], r + 2)
    cc0, cc1 = max(0, c - 1), min(h.shape[1], c + 2)
    patch = h[rr0:rr1, cc0:cc1]
    pok = ok[rr0:rr1, cc0:cc1]
    if patch.shape != (3, 3) or not np.all(pok):
        return None
    idx = np.arange(-1, 2, dtype=float)
    dxk = np.tile(idx[None, :], (3, 1))
    dyk = np.tile(idx[:, None], (1, 3))
    # rows are x, columns are y: d/drow comes from dyk, d/dcol from dxk
    d_row = float((dyk * patch).sum()) / 6.0
    d_col = float((dxk * patch).sum()) / 6.0
    if abs(d_row) < 1e-9 and abs(d_col) < 1e-9:
        return None
    norm = np.hypot(d_row, d_col)
    # sample along the gradient direction (nearest-cell sampling)
    half = n // 2
    vals = []
    for i in range(-half, half + 1):
        rr = int(round(r + i * d_row / norm))
        cc = int(round(c + i * d_col / norm))
        if not (0 <= rr < h.shape[0] and 0 <= cc < h.shape[1]) or not ok[rr, cc]:
            return None
        vals.append(h[rr, cc])
    v = np.asarray(vals, float)
    x = np.arange(n, dtype=float)
    coef = np.polyfit(x, v, 1)
    resid = float(np.sqrt(np.mean((v - np.polyval(coef, x)) ** 2)))
    rng = float(v.max() - v.min())
    resid_norm = resid / rng if rng > 1e-6 else 0.0

    d = np.diff(v)
    max_jump = float(np.abs(d).max())
    riser_idx = np.nonzero(np.abs(d) >= 0.05)[0]
    n_risers = int(riser_idx.size)
    med_riser = float(np.median(np.abs(d[riser_idx]))) if n_risers else 0.0
    if n_risers:
        gaps = np.diff(riser_idx) if n_risers >= 2 else np.array([n - 1])
        med_tread = float(np.median(gaps)) if gaps.size else 0.0
    else:
        med_tread = 0.0
    ratio = med_riser / (med_tread * RES) if med_tread > 0 else float("inf")
    return resid, resid_norm, max_jump, n_risers, med_riser, med_tread, ratio


def _planarity(h: np.ndarray, ok: np.ndarray, r: int, c: int, n: int = 7):
    half = n // 2
    if r - half < 0 or c - half < 0 or r + half + 1 > h.shape[0] or c + half + 1 > h.shape[1]:
        return None
    p = h[r - half:r + half + 1, c - half:c + half + 1]
    pok = ok[r - half:r + half + 1, c - half:c + half + 1]
    if not np.all(pok):
        return None
    yy, xx = np.mgrid[0:n, 0:n]
    A = np.column_stack([xx.ravel(), yy.ravel(), np.ones(n * n)])
    coef, *_ = np.linalg.lstsq(A, p.ravel(), rcond=None)
    fit = (A @ coef).reshape(n, n)
    resid = float(np.sqrt(np.mean((p - fit) ** 2)))
    rng = float(p.max() - p.min())
    return resid, (resid / rng if rng > 1e-6 else 0.0)


def _grid(kind: str):
    x = (np.arange(N)[:, None] + 0.5) * RES * np.ones((1, N))
    y = (np.arange(N)[None, :] + 0.5) * RES * np.ones((N, 1))
    ok = np.ones((N, N), bool)
    if kind == "stairs_synth":
        h = np.floor(x / 0.30) * 0.15
    elif kind == "ramp_smooth":
        h = x * TAN30
    elif kind == "ramp_rough":
        rng = np.random.default_rng(0)
        h = x * TAN30 + rng.normal(0.0, 0.010, size=(N, N))
        rocks = rng.random((N, N)) < 0.03
        h = h + rocks * rng.uniform(0.01, 0.03, size=(N, N))
    elif kind == "ramp_stepped":
        h = np.floor(x / 0.17) * 0.10
    elif kind == "stairs_rot45":
        u = (x * np.cos(np.pi / 4) + y * np.sin(np.pi / 4))
        h = np.floor(np.maximum(u, 0.0) / 0.30) * 0.15
    elif kind == "stairs_rot90":
        h = np.floor(np.maximum(y, 0.0) / 0.30) * 0.15
    else:
        raise ValueError(kind)
    return h, ok


def _sample(kind: str):
    h, ok = _grid(kind)
    rows = []
    for r in range(20, N - 20, 3):
        for c in range(20, N - 20, 3):
            m = _metrics(h, ok, r, c)
            if m is None:
                continue
            p = _planarity(h, ok, r, c)
            rows.append((*m, np.nan if p is None else p[0], np.nan if p is None else p[1]))
    a = np.asarray(rows, float)
    return a


def _summary(name: str, a: np.ndarray) -> None:
    if len(a) == 0:
        print(f"  {name}: no samples")
        return
    print(f"  {name} (n={len(a)}):")
    labels = ["resid", "resid_norm", "max_jump", "n_risers", "med_riser", "med_tread", "ratio", "p2d_resid", "p2d_norm"]
    for i, lab in enumerate(labels):
        col = a[:, i]
        col = col[np.isfinite(col)]
        if col.size == 0:
            continue
        print(
            f"    {lab:12s} min={np.min(col):7.4f} p50={np.median(col):7.4f} "
            f"max={np.max(col):7.4f}"
        )


def _depth_plateaus(points: np.ndarray, start_x: float) -> list[dict]:
    """Find flat runs in a forward strip without using scene geometry."""
    width = 0.025
    x, y, z = points.T
    keep = (np.abs(y) <= 0.20) & (x > start_x) & (x < start_x + 3.0)
    bins = np.floor((x[keep] - start_x) / width).astype(int)
    heights = z[keep]
    centers = []
    levels = []
    plateaus = []

    def close_run():
        if len(levels) < 3:
            return
        rise_per_m = float(np.polyfit(centers, levels, 1)[0])
        if abs(rise_per_m) <= 0.06:
            plateaus.append({"x0": centers[0] - width / 2, "x1": centers[-1] + width / 2,
                             "z": float(np.median(levels))})

    for b in range(round(3.0 / width)):
        values = heights[bins == b]
        center = start_x + (b + 0.5) * width
        level = None
        if values.size >= 12:
            q10, med, q90 = np.quantile(values, [0.1, 0.5, 0.9])
            if q90 - q10 <= 0.04:
                level = float(med)
        if level is None or (levels and np.ptp([*levels, level]) > 0.03):
            close_run()
            centers, levels = [], []
        if level is not None:
            centers.append(center)
            levels.append(level)
    close_run()
    return plateaus


def _count_rises(plateaus: list[dict]) -> int:
    return sum(0.08 <= b["z"] - a["z"] <= 0.24 and b["x0"] - a["x1"] <= 0.12
               for a, b in zip(plateaus, plateaus[1:]))


def _min_step_ratio(plateaus: list[dict]) -> float | None:
    """Estimate rise/tread from pairs of consecutive detected boundaries."""
    edges = []
    for a, b in zip(plateaus, plateaus[1:]):
        rise = b["z"] - a["z"]
        gap = b["x0"] - a["x1"]
        edges.append(((a["x1"] + b["x0"]) / 2, rise)
                     if 0.08 <= rise <= 0.16 and 0 <= gap <= 0.12 else None)
    ratios = [(a[1] + b[1]) / (2 * (b[0] - a[0]))
              for a, b in zip(edges, edges[1:])
              if a is not None and b is not None and b[0] - a[0] >= 0.10]
    return min(ratios, default=None)


def _project_heading(points: np.ndarray, angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return points @ np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _coarse_depth_heading(points: np.ndarray) -> float | None:
    """Estimate the uphill axis from equal-weight raw-depth bins in robot axes."""
    x, y, z = points.T
    keep = (x >= 0.55) & (x < 2.4) & (np.abs(y) <= 0.45) & (z >= 0.07)
    xy = np.column_stack((x[keep], y[keep]))
    bins = np.floor(xy / 0.10).astype(int)
    keys, inverse = np.unique(bins, axis=0, return_inverse=True)
    heights = z[keep]
    cells = []
    for k, ij in enumerate(keys):
        values = heights[inverse == k]
        if values.size >= 8:
            cells.append([*((ij + 0.5) * 0.10), float(np.median(values))])
    if len(cells) < 8:
        return None
    samples = np.asarray(cells)
    design = np.column_stack((samples[:, :2], np.ones(len(samples))))
    fit, _, rank, _ = np.linalg.lstsq(design, samples[:, 2], rcond=None)
    if rank < 3 or fit[0] <= 0.08:
        return None
    angle = float(np.arctan2(fit[1], fit[0]))
    return angle if abs(angle) <= np.deg2rad(45) else None


def _scan_raw_headings(points: np.ndarray, pose: np.ndarray) -> list[dict]:
    """Evaluate route-forward strips using the camera pose, without a terrain axis."""
    rel = points - np.array([pose[0], pose[1], 0.0])
    rows = []
    for offset in range(-45, 46, 15):
        angle = pose[2] + np.deg2rad(offset)
        plateaus = _depth_plateaus(_project_heading(rel, angle), 0.0)
        rows.append({"heading_deg": float(np.rad2deg(angle)), "rises": _count_rises(plateaus),
                     "step_ratio": _min_step_ratio(plateaus)})
    return rows


def _scan_estimated_direction(points: np.ndarray, pose: np.ndarray) -> dict | None:
    robot_points = _project_heading(points - np.array([pose[0], pose[1], 0.0]), pose[2])
    heading = _coarse_depth_heading(robot_points)
    if heading is None:
        return None
    plateaus = _depth_plateaus(_project_heading(robot_points, heading), 0.0)
    return {"heading_deg": float(np.rad2deg(pose[2] + heading)),
            "rises": _count_rises(plateaus), "step_ratio": _min_step_ratio(plateaus)}


def _probe_raw_depth(view_sweep: bool = False, scan_headings: bool = False,
                     paired_views: bool = False, view_count: int = 2,
                     approach_views: bool = False) -> None:
    """Measure depth support inside known tread interiors before map fusion."""
    import json
    from itertools import product

    import mujoco

    from terrain_nav.adapters.sim_mujoco.controller import quat_to_matrix, reset_for_policy
    from terrain_nav.adapters.sim_mujoco.model import DepthCamera
    from terrain_nav.adapters.sim_mujoco.scenarios import SceneParams, _box, build_spec, compile_scene
    from terrain_nav.core.perception.depth import backproject, body_to_world, optical_to_body
    from terrain_nav.sim.run_sim import CAMERA_T, robot_pose

    p = SceneParams()
    if approach_views:
        poses = list(product((1.277, 1.10, 0.85, 0.65, 0.45), (0.354,), (0, 20, 47)))
    elif view_sweep:
        poses = list(product((0.45, 0.85), (-0.2, 0.0, 0.2), (-15, 0, 15)))
    else:
        poses = [(x, 0.0, 0) for x in (0.0, 0.45, 0.85, 1.15)]
    controls = (("stairs", "stairs", p), ("slope", "slope", p), ("flat", "flat", p),
                ("steep_slope", "slope", SceneParams(slope_deg=30.0)))
    if approach_views:
        controls = controls[:1]
    elif scan_headings:
        controls += (("stairs_rot30", "stairs", p),
                     ("single_step", "stairs", SceneParams(stair_count=1)),
                     ("stepped_slope", "stairs", SceneParams(stair_rise=0.10, stair_tread=0.17)),
                     ("rough_slope", "slope", SceneParams(slope_deg=30.0)),
                     ("drop", "flat", p))
    for label, scene, params in controls:
        if label in {"stairs_rot30", "rough_slope", "drop"}:
            spec = build_spec(scene, params)
            if label == "stairs_rot30":
                angle = np.deg2rad(30.0)
                c, s = np.cos(angle), np.sin(angle)
                for geom in spec.worldbody.geoms[-(params.stair_count + 1):]:
                    x, y, z = geom.pos
                    dx = x - params.start_x
                    geom.pos = [params.start_x + c * dx - s * y, s * dx + c * y, z]
                    geom.quat = [np.cos(angle / 2), 0.0, 0.0, np.sin(angle / 2)]
            elif label == "rough_slope":
                ramp = spec.worldbody.geoms[-1]
                rotation = quat_to_matrix(ramp.quat)
                for offset, bump in zip(np.linspace(-1.0, 1.0, 9),
                                        (0.01, 0.02, 0.01, 0.015, 0.02, 0.01, 0.02, 0.015, 0.01)):
                    local = np.array([offset, 0.0, ramp.size[2] + bump / 2])
                    _box(spec, ramp.pos + rotation @ local, (0.045, ramp.size[1], bump / 2),
                         quat=ramp.quat.tolist())
            else:
                _box(spec, (-0.25, 0.0, 0.10), (1.75, 1.0, 0.10))
            model = spec.compile()
            data = mujoco.MjData(model)
        else:
            model, data = compile_scene(scene, params)
        cam = DepthCamera(model, width=320, height=240)
        try:
            intrinsics = cam.intrinsics()

            def capture(start_x, start_y, yaw):
                reset_for_policy(model, data, xy=(start_x, start_y))
                if label == "drop":
                    data.qpos[2] += 0.20
                half_yaw = np.deg2rad(yaw) / 2
                data.qpos[3:7] = [np.cos(half_yaw), 0.0, 0.0, np.sin(half_yaw)]
                mujoco.mj_forward(model, data)
                depth = cam.render_depth(data)
                optical = backproject(depth, intrinsics, min_range=0.25, max_range=5.0)
                pose = robot_pose(data)
                world = body_to_world(optical_to_body(optical, CAMERA_T), pose,
                                      height=float(data.qpos[2]))
                return world, pose

            for start_x, start_y, yaw in poses:
                world, pose = capture(start_x, start_y, yaw)
                if scan_headings:
                    strips = _scan_raw_headings(world, pose)
                    estimated = _scan_estimated_direction(world, pose)
                    union = None
                    if paired_views:
                        history = [capture(start_x - 0.15 * k, start_y, yaw)[0]
                                   for k in range(1, view_count)]
                        union = _scan_estimated_direction(np.concatenate([world, *history]), pose)
                    ratio_pass = any(row["step_ratio"] is not None and row["step_ratio"] < np.tan(np.deg2rad(28))
                                     for row in strips)
                    print(json.dumps({"scene": label, "start_x": start_x, "start_y": start_y,
                                      "yaw_deg": yaw, "strips": strips,
                                      "max_rises": max(row["rises"] for row in strips),
                                      "ratio_pass": ratio_pass, "estimated": estimated,
                                      "view_union": union, "view_count": view_count if paired_views else 1}))
                    continue
                x, y, z = world.T
                treads = []
                for index in range(p.stair_count):
                    center = p.start_x + (index + 0.5) * p.stair_tread
                    height = (index + 1) * p.stair_rise
                    inside = ((np.abs(x - center) <= 0.3 * p.stair_tread)
                              & (np.abs(y) <= 0.25 * p.stair_width))
                    values = z[inside]
                    hit = int(np.count_nonzero(np.abs(values - height) <= 0.02))
                    treads.append({
                        "tread": index + 1,
                        "expected_height": height,
                        "points": int(values.size),
                        "near_height": hit,
                        "fraction": hit / values.size if values.size else None,
                        "median_height": float(np.median(values)) if values.size else None,
                    })
                plateaus = _depth_plateaus(world, start_x)
                rises = _count_rises(plateaus)
                summary = {"scene": label, "start_x": start_x, "start_y": start_y,
                           "yaw_deg": yaw, "treads": treads,
                           "blind_plateaus": plateaus, "candidate_rises": rises}
                if approach_views:
                    summary["estimated"] = _scan_estimated_direction(world, pose)
                print(json.dumps(summary))
        finally:
            cam.close()


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--live", action="store_true", help="also probe the live stairs-scene map")
    ap.add_argument("--raw-depth", action="store_true",
                    help="measure support for known tread heights before map fusion")
    ap.add_argument("--raw-view-sweep", action="store_true",
                    help="vary lateral position and yaw in the raw-depth probe")
    ap.add_argument("--raw-direction-sweep", action="store_true",
                    help="scan headings in depth without a known terrain direction")
    ap.add_argument("--raw-paired-views", action="store_true",
                    help="compare a short view union with the current frame")
    ap.add_argument("--raw-view-count", type=int, choices=(2, 4),
                    help="number of views in the union (default: 2)")
    ap.add_argument("--raw-approach-views", action="store_true",
                    help="compare visibility at fixed poses near the stairs failure")
    args = ap.parse_args()
    if args.raw_view_sweep and not args.raw_depth:
        ap.error("--raw-view-sweep requires --raw-depth")
    if args.raw_direction_sweep and not args.raw_depth:
        ap.error("--raw-direction-sweep requires --raw-depth")
    if args.raw_paired_views and not args.raw_direction_sweep:
        ap.error("--raw-paired-views requires --raw-direction-sweep")
    if args.raw_view_count is not None and not args.raw_paired_views:
        ap.error("--raw-view-count requires --raw-paired-views")
    if args.raw_approach_views and (not args.raw_depth or args.raw_view_sweep or args.raw_direction_sweep):
        ap.error("--raw-approach-views requires --raw-depth and excludes other sweeps")
    if args.raw_depth:
        if args.live:
            ap.error("--raw-depth and --live select different experiments")
        _probe_raw_depth(args.raw_view_sweep, args.raw_direction_sweep,
                         args.raw_paired_views, args.raw_view_count or 2, args.raw_approach_views)
        return 0

    print("=== synthetic separation gate ===")
    for kind in ("stairs_synth", "ramp_smooth", "ramp_rough", "ramp_stepped", "stairs_rot45", "stairs_rot90"):
        _summary(kind, _sample(kind))

    if args.live:
        from terrain_nav.adapters.sim_mujoco.controller import PolicyController, reset_for_policy
        from terrain_nav.adapters.sim_mujoco.model import DepthCamera
        from terrain_nav.adapters.sim_mujoco.scenarios import compile_scene
        from terrain_nav.core.perception.depth import backproject, body_to_world, optical_to_body
        from terrain_nav.core.pipeline import NavigationPipeline
        from terrain_nav.core.planning.footprint import FootprintSpec
        from terrain_nav.sim.run_sim import CAMERA_T, PIPE_CFG, robot_pose

        model, data = compile_scene("stairs")
        reset_for_policy(model, data)
        ctrl = PolicyController(model, data)
        cam = DepthCamera(model, width=320, height=240)
        K = cam.intrinsics()
        pipe = NavigationPipeline(
            goal_xy=np.array([4.0, 0.0]),
            cfg=PIPE_CFG,
            footprint_spec=FootprintSpec(0.75, 0.40, 0.05, 0.10),
        )
        for step in range(300):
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

        h_raw, _, _, _, ok_raw = pipe.elev._fill()
        print("\n=== live stairs map (raw filled height) ===")
        for xy in ((1.4, 0.5), (1.5, 0.5), (1.6, 0.5), (1.8, 0.5), (2.0, 0.5), (2.2, 0.5)):
            r, c = pipe._world_to_elev_rc(np.array([xy]))[0]
            m = _metrics(h_raw, ok_raw, int(r), int(c))
            p = _planarity(h_raw, ok_raw, int(r), int(c))
            print(f"  {xy}: {None if m is None else np.round(m, 4).tolist()}  planarity={None if p is None else np.round(p, 4).tolist()}")
        cam.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
