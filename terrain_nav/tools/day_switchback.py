"""What-if: can a switchback route make the 12 deg slope reachable?

The production planner always draws near-straight paths up the fall line, where
the policy's sustained-climb limit is ~8 deg. A diagonal traverse of the same
uniform ramp has a lower effective grade per metre travelled. This runner keeps
the production mapping, follower and controller, but injects a fixed switchback
`PathPlan` instead of the pipeline's own plan. Diagnostic only.

Run:
    python -m terrain_nav.tools.day_switchback --steps 3000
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
from terrain_nav.core.control.path_follower import FollowerConfig  # noqa: E402
from terrain_nav.core.pipeline import NavigationPipeline  # noqa: E402
from terrain_nav.core.planning.footprint import FootprintSpec  # noqa: E402
from terrain_nav.core.types import PathPlan  # noqa: E402
from terrain_nav.sim.run_sim import CAMERA_T, PIPE_CFG, robot_pose  # noqa: E402

def build_waypoints(amp: float) -> np.ndarray:
    return np.array([
        [0.00, 0.00],
        [0.60, 0.00],
        [1.20, 0.00],
        [1.70, amp],
        [2.20, -amp],
        [2.70, amp],
        [3.20, -amp],
        [3.70, 0.00],
        [4.00, 0.00],
    ])


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=3000)
    ap.add_argument("--speed", type=float, default=0.5)
    ap.add_argument("--goal", type=float, nargs=2, default=(4.0, 0.0))
    ap.add_argument("--slope-width", type=float, default=None)
    ap.add_argument("--amplitude", type=float, default=0.40)
    ap.add_argument("--lookahead", type=float, default=None)
    args = ap.parse_args()

    params = None if args.slope_width is None else SceneParams(slope_width=args.slope_width)
    model, data = compile_scene("slope", params)
    reset_for_policy(model, data)
    ctrl = PolicyController(model, data)
    cam = DepthCamera(model, width=320, height=240)
    K = cam.intrinsics()
    follower_cfg = None
    if args.lookahead is not None:
        follower_cfg = FollowerConfig(
            lookahead_base=args.lookahead,
            lookahead_gain=0.30,
            lookahead_min=args.lookahead,
            lookahead_max=args.lookahead * 2.0,
            cross_track_gain=1.2,
            cross_track_correction_max=0.40,
        )
    pipe = NavigationPipeline(
        goal_xy=np.array(args.goal, float),
        cfg=PIPE_CFG,
        footprint_spec=FootprintSpec(0.75, 0.40, 0.05, 0.10),
        follower_cfg=follower_cfg,
    )

    waypoints = build_waypoints(args.amplitude)
    wp = np.column_stack([waypoints, np.zeros(len(waypoints))])
    plan = PathPlan(
        stamp_ns=0, plan_id=1, map_version=0, waypoints=wp,
        headings=np.zeros(len(wp)), speed_limits=np.full(len(wp), args.speed),
        curvature=np.zeros(len(wp)), posture=np.zeros(len(wp), np.int8),
        goal_xy=np.array(args.goal, float), status="ok",
    )

    t0 = time.monotonic()
    reached = False
    step = 0
    last_cmd = None
    for step in range(args.steps):
        pose = robot_pose(data)
        depth = cam.render_depth(data)
        pts = backproject(depth, K, min_range=0.25, max_range=5.0)
        pts = body_to_world(optical_to_body(pts, CAMERA_T), pose, height=float(data.qpos[2]))

        # Keep the production map update path, then use its feasibility mask.
        pipe.tick(step * 20_000_000, pose, pts, dt=0.02, ground_z=float(data.qpos[2]) - 0.39)
        result = pipe.trav.compute(pipe.elev, step * 20_000_000)
        pipe._clearance = pipe._clearance_map()
        map_cost, blocked = pipe._apply_clearance_to_cost(result.cost, return_blocked=True)
        _, free = pipe._apply_support(map_cost, result.lethal, blocked, pose)

        follow, cmd = pipe.follower.compute(
            plan, pose, free, pipe.elev.origin, pipe.elev.params.resolution,
            stamp_ns=step * 20_000_000, command_id=step,
        )
        last_cmd = cmd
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
        "scene": "slope", "whatif": "switchback", "speed": args.speed,
        "steps": step + 1, "reached": reached,
        "final_pose": [float(v) for v in robot_pose(data)],
        "last_reason": None if last_cmd is None else "cmd" if last_cmd else "veto",
        "sim_time_s": round((step + 1) * 0.02, 2),
        "wall_time_s": round(time.monotonic() - t0, 1),
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
