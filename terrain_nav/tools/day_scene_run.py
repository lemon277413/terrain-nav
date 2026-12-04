"""D-alternative: run the UNMODIFIED production pipeline on a scene variant.

Used to separate navigation-stack capability from locomotion-policy capability:
the production `run_sim` loop is replicated here, but `SceneParams` may be
overridden (e.g. a 6 deg slope or a 0.05 m riser staircase). The pipeline,
controller, assets and command path are the production ones.

Read-only diagnostic: no production file is modified.

Run:
    python -m terrain_nav.tools.day_scene_run --scene slope --slope-deg 6 --steps 3000
    python -m terrain_nav.tools.day_scene_run --scene stairs --stair-rise 0.05 --steps 2000
"""

from __future__ import annotations

import argparse
import json
import os
import time

os.environ.setdefault("MUJOCO_GL", "glfw")

import numpy as np  # noqa: E402

from terrain_nav.adapters.sim_mujoco.controller import PolicyController, reset_for_policy  # noqa: E402
from terrain_nav.adapters.sim_mujoco.model import DepthCamera  # noqa: E402
from terrain_nav.adapters.sim_mujoco.scenarios import SceneParams, compile_scene  # noqa: E402
from terrain_nav.core.perception.depth import backproject, body_to_world, optical_to_body  # noqa: E402
from terrain_nav.core.pipeline import NavigationPipeline  # noqa: E402
from terrain_nav.core.planning.footprint import FootprintSpec  # noqa: E402
from terrain_nav.sim.run_sim import CAMERA_T, PIPE_CFG, robot_pose  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True, choices=["slope", "stairs", "flat", "narrow", "obstacle"])
    ap.add_argument("--steps", type=int, default=2000)
    ap.add_argument("--slope-deg", type=float, default=None)
    ap.add_argument("--stair-rise", type=float, default=None)
    ap.add_argument("--stair-tread", type=float, default=None)
    ap.add_argument("--stair-width", type=float, default=None)
    ap.add_argument("--goal", type=float, nargs=2, default=(4.0, 0.0))
    args = ap.parse_args()

    over = {}
    if args.slope_deg is not None:
        over["slope_deg"] = args.slope_deg
    if args.stair_rise is not None:
        over["stair_rise"] = args.stair_rise
    if args.stair_tread is not None:
        over["stair_tread"] = args.stair_tread
    if args.stair_width is not None:
        over["stair_width"] = args.stair_width
    model, data = compile_scene(args.scene, SceneParams(**over) if over else None)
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
    for step in range(args.steps):
        pose = robot_pose(data)
        depth = cam.render_depth(data)
        pts = backproject(depth, K, min_range=0.25, max_range=5.0)
        pts = body_to_world(optical_to_body(pts, CAMERA_T), pose, height=float(data.qpos[2]))
        out = pipe.tick(step * 20_000_000, pose, pts, dt=0.02, ground_z=float(data.qpos[2]) - 0.39)
        last = out
        if out.command is not None:
            ctrl.set_command(out.command.vx, out.command.vy, out.command.wz)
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
        "overrides": over,
        "steps": step + 1,
        "reached": reached,
        "final_pose": [float(v) for v in robot_pose(data)],
        "final_state": None if last is None else last.state.value,
        "sim_time_s": round((step + 1) * 0.02, 2),
        "wall_time_s": round(time.monotonic() - t0, 1),
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
