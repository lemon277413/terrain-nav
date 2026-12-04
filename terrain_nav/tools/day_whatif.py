"""What-if diagnostic: original scene with deterministic planning / speed floor.

NOT production. The production pipeline object is used unchanged; this runner
only wraps two seams *inside this process* to test whether the candidate fixes
would move the ORIGINAL scenes:

  --deterministic-astar : force astar timeout_s=1e9 (no wall-clock branch)
  --speed-floor X       : raise 0 < vx < X to X (policy walks only >=~0.30)

The production entry point, configs, thresholds and command path are untouched.

Run:
    python -m terrain_nav.tools.day_whatif --scene slope --steps 2000 --deterministic-astar
    python -m terrain_nav.tools.day_whatif --scene stairs --steps 2000 --speed-floor 0.30
"""

from __future__ import annotations

import argparse
import json
import os
import time
from dataclasses import replace

os.environ.setdefault("MUJOCO_GL", "glfw")

import numpy as np  # noqa: E402

from terrain_nav.adapters.sim_mujoco.controller import PolicyController, reset_for_policy  # noqa: E402
from terrain_nav.adapters.sim_mujoco.model import DepthCamera  # noqa: E402
from terrain_nav.adapters.sim_mujoco.scenarios import compile_scene  # noqa: E402
from terrain_nav.core.perception.depth import backproject, body_to_world, optical_to_body  # noqa: E402
from terrain_nav.core.pipeline import NavigationPipeline  # noqa: E402
from terrain_nav.core.planning.footprint import FootprintSpec  # noqa: E402
from terrain_nav.sim.run_sim import CAMERA_T, PIPE_CFG, robot_pose  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True)
    ap.add_argument("--steps", type=int, default=2000)
    ap.add_argument("--goal", type=float, nargs=2, default=(4.0, 0.0))
    ap.add_argument("--deterministic-astar", action="store_true")
    ap.add_argument("--speed-floor", type=float, default=None)
    args = ap.parse_args()

    if args.deterministic_astar:
        import terrain_nav.core.pipeline as pl

        real = pl.astar

        def no_timeout(cost, start, goal, **kw):
            kw["timeout_s"] = 1e9
            kw.setdefault("max_expansions", 150_000)
            return real(cost, start, goal, **kw)

        pl.astar = no_timeout

    model, data = compile_scene(args.scene)
    reset_for_policy(model, data)
    ctrl = PolicyController(model, data)
    cam = DepthCamera(model, width=320, height=240)
    K = cam.intrinsics()
    pipe = NavigationPipeline(
        goal_xy=np.array(args.goal, float),
        cfg=PIPE_CFG,
        footprint_spec=FootprintSpec(0.75, 0.40, 0.05, 0.10),
    )

    t0 = time.monotonic()
    reached = False
    last = None
    step = 0
    floor_hits = 0
    for step in range(args.steps):
        pose = robot_pose(data)
        depth = cam.render_depth(data)
        pts = backproject(depth, K, min_range=0.25, max_range=5.0)
        pts = body_to_world(optical_to_body(pts, CAMERA_T), pose, height=float(data.qpos[2]))
        out = pipe.tick(step * 20_000_000, pose, pts, dt=0.02, ground_z=float(data.qpos[2]) - 0.39)
        last = out
        cmd = out.command
        if cmd is not None and args.speed_floor is not None and 0.0 < cmd.vx < args.speed_floor:
            cmd = replace(cmd, vx=args.speed_floor)
            floor_hits += 1
        if cmd is not None:
            ctrl.set_command(cmd.vx, cmd.vy, cmd.wz)
        else:
            ctrl.set_command(0.0, 0.0, 0.0)
        dist = float(np.linalg.norm(np.array(args.goal) - pose[:2]))
        if dist < 0.25:
            reached = True
            break
        ctrl.step()
    cam.close()

    print(json.dumps({
        "scene": args.scene,
        "whatif": {"deterministic_astar": args.deterministic_astar,
                   "speed_floor": args.speed_floor, "floor_hits": floor_hits},
        "steps": step + 1,
        "reached": reached,
        "final_pose": [float(v) for v in robot_pose(data)],
        "final_state": None if last is None else last.state.value,
        "sim_time_s": round((step + 1) * 0.02, 2),
        "wall_time_s": round(time.monotonic() - t0, 1),
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
