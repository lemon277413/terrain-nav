"""End-to-end simulation: depth -> map -> plan -> policy -> robot.

Usage:
    python -m terrain_nav.sim.run_sim --scene flat --steps 200
    python -m terrain_nav.sim.run_sim --scene stairs --steps 600 --viewer
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path
from typing import Callable

os.environ.setdefault("MUJOCO_GL", "glfw")

import numpy as np  # noqa: E402

from terrain_nav.adapters.sim_mujoco.controller import (  # noqa: E402
    PolicyController,
    quat_to_matrix,
    reset_for_policy,
)
from terrain_nav.adapters.sim_mujoco.model import (  # noqa: E402
    CAMERA_NAME,
    DepthCamera,
    camera_extrinsics,
)
from terrain_nav.adapters.sim_mujoco.scenarios import SCENES, compile_scene  # noqa: E402
from terrain_nav.core.perception.depth import backproject, optical_to_body  # noqa: E402
from terrain_nav.core.pipeline import NavigationPipeline, PipelineConfig  # noqa: E402
from terrain_nav.core.planning.footprint import FootprintSpec  # noqa: E402
from terrain_nav.core.safety.state_machine import State  # noqa: E402
from terrain_nav.core.types import OPTICAL_TO_BODY_4  # noqa: E402

CAMERA_T = camera_extrinsics()  # includes the 15 deg pitch and the mount offset

PIPE_CFG = PipelineConfig(
    elev_origin=np.array([-2.0, -3.0]),
    elev_dims=(200, 120),  # 10 m x 6 m at 0.05 m
    occ_origin=np.array([-3.0, -4.0, 0.0]),
    occ_dims=(160, 120, 24),  # 16 m x 12 m x 2.4 m at 0.10 m
)


def yaw_from_quat(quat_wxyz: np.ndarray) -> float:
    R = quat_to_matrix(quat_wxyz)
    return float(np.arctan2(R[1, 0], R[0, 0]))


def robot_pose(data) -> np.ndarray:
    return np.array([float(data.qpos[0]), float(data.qpos[1]), yaw_from_quat(np.asarray(data.qpos[3:7]))])


def body_points_to_world(points_body: np.ndarray, qpos: np.ndarray) -> np.ndarray:
    """Project body-frame points with the full free-joint attitude.

    MuJoCo stores the base orientation in ``qpos[3:7]`` as a wxyz quaternion;
    row vectors transform as ``p_world = p_body @ R.T + qpos[:3]``.
    """
    qpos = np.asarray(qpos, dtype=float)
    return np.asarray(points_body, dtype=float) @ quat_to_matrix(qpos[3:7]).T + qpos[:3]


def run(
    scene: str,
    steps: int,
    *,
    goal: tuple[float, float] = (4.0, 0.0),
    viewer: bool = False,
    render_every: int = 1,
    verbose: bool = True,
    diagnostics_jsonl: Path | None = None,
    initialize: Callable | None = None,
    observe: Callable | None = None,
) -> dict:
    model, data = compile_scene(scene)
    reset_for_policy(model, data)
    if initialize is not None:
        initialize(model, data)
    controller = PolicyController(model, data)
    cam = DepthCamera(model, width=320, height=240)
    K = cam.intrinsics()

    diagnostic_rows: list[dict[str, object]] = []
    pipe = NavigationPipeline(
        goal_xy=np.array(goal, float),
        cfg=PIPE_CFG,
        footprint_spec=FootprintSpec(length=0.75, width=0.40, margin=0.05, cell_size=0.10),
        diagnostic_sink=diagnostic_rows.append if diagnostics_jsonl is not None else None,
    )

    view = None
    if viewer:
        import mujoco.viewer

        view = mujoco.viewer.launch_passive(model, data)

    t0 = time.monotonic()
    last_state = None
    reached = False
    try:
        for step in range(steps):
            if view is not None and not view.is_running():
                break

            pose = robot_pose(data)
            if step % render_every == 0:
                depth = cam.render_depth(data)
                pts_opt = backproject(depth, K, min_range=0.25, max_range=5.0)
                if len(pts_opt):
                    pts_body = optical_to_body(pts_opt, CAMERA_T)
                    pts_world = body_points_to_world(pts_body, data.qpos[:7])
                else:
                    pts_world = np.zeros((0, 3))
            else:
                pts_world = np.zeros((0, 3))

            out = pipe.tick(
                now_ns=step * 20_000_000,
                pose_xyyaw=pose,
                points_world=pts_world,
                dt=0.02,
                ground_z=float(data.qpos[2]) - 0.39,
            )

            if diagnostics_jsonl is not None:
                diagnostic_rows.append(
                    {
                        "event": "tick",
                        "step": int(step),
                        "now_ns": int(step * 20_000_000),
                        "pose": [float(v) for v in pose],
                        "body_z": float(data.qpos[2]),
                        "state": out.state.value,
                        "reason": out.reason,
                        "map_version": int(pipe.elev.map_version),
                        "plan_id": None if out.plan is None else int(out.plan.plan_id),
                        "plan_status": None if out.plan is None else out.plan.status,
                        "command": None
                        if out.command is None
                        else {
                            "vx": float(out.command.vx),
                            "vy": float(out.command.vy),
                            "wz": float(out.command.wz),
                            "command_id": int(out.command.command_id),
                            "plan_id": int(out.command.plan_id),
                        },
                    }
                )

            if out.command is not None:
                controller.set_command(out.command.vx, out.command.vy, out.command.wz)
            else:
                controller.set_command(0.0, 0.0, 0.0)

            dist = float(np.linalg.norm(np.array(goal) - pose[:2]))
            stop = observe(step, model, data, controller, out) if observe is not None else False
            if dist < 0.25:
                reached = True
                break
            if stop:
                break

            controller.step()

            if view is not None:
                view.sync()

            if verbose and (out.state != last_state or step % 50 == 0):
                print(
                    f"step {step:4d} state={out.state.value:12s} pose=({pose[0]:.2f},{pose[1]:.2f},{np.degrees(pose[2]):.0f}deg) "
                    f"z={data.qpos[2]:.3f} goal_d={dist:.2f} cmd={None if out.command is None else round(out.command.vx,2)}"
                )
                last_state = out.state
    finally:
        if view is not None:
            view.close()
        cam.close()

    elapsed = time.monotonic() - t0
    result = {
        "scene": scene,
        "steps": step + 1,
        "reached": reached,
        "final_pose": robot_pose(data).tolist(),
        "final_state": pipe.fsm.state.value,
        "wall_time_s": elapsed,
        "sim_time_s": (step + 1) * 0.02,
    }
    if diagnostics_jsonl is not None:
        path = Path(diagnostics_jsonl)
        path.parent.mkdir(parents=True, exist_ok=True)
        diagnostic_rows.append({"event": "run_result", **result})
        path.write_text(
            "".join(json.dumps(row, ensure_ascii=False) + "\n" for row in diagnostic_rows),
            encoding="utf-8",
        )
        result["diagnostics_jsonl"] = str(path)
    if verbose:
        print(result)
    return result


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", choices=SCENES, default="flat")
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--goal", type=float, nargs=2, default=(4.0, 0.0))
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument(
        "--diagnostics-jsonl",
        type=Path,
        default=None,
        help="write passive planning/FSM/tick diagnostics after the run",
    )
    args = ap.parse_args(argv)

    res = run(
        args.scene,
        args.steps,
        goal=tuple(args.goal),
        viewer=args.viewer,
        verbose=not args.quiet,
        diagnostics_jsonl=args.diagnostics_jsonl,
    )
    return 0 if res["reached"] or res["steps"] < args.steps else 1


if __name__ == "__main__":
    sys.exit(main())
