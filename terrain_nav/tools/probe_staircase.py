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


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--live", action="store_true", help="also probe the live stairs-scene map")
    args = ap.parse_args()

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
