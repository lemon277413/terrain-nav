"""Replay identical MuJoCo depth frames into two passive mapping branches."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from unittest.mock import patch

import numpy as np

from terrain_nav.adapters.sim_mujoco.controller import PolicyController, quat_to_matrix
from terrain_nav.core.control.path_follower import free_run_ahead
from terrain_nav.core.perception.depth import body_to_world
from terrain_nav.core.pipeline import NavigationPipeline
from terrain_nav.sim import run_sim
from terrain_nav.tools.probe_slope_transition import _run_flush_navigation


MAP_TARGETS = {
    "slope": (3.625, 0.175),
    "stock-slope": (1.525, -0.025),
    "stairs": (1.475, 0.475),
}


def capture(steps: int, stride: int, scene: str = "slope") -> tuple[dict, list[tuple]]:
    frames = []
    active = None

    class CaptureController(PolicyController):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            nonlocal active
            active = self

    def capture_cloud(points, qpos):
        # Live pipeline keeps the historical yaw-only projection so the captured
        # trajectory matches the old reference; the full attitude is replayed later.
        data = active.data
        pose = run_sim.robot_pose(data)
        index = round(float(data.time) / 0.02)
        cloud = np.asarray(points, dtype=np.float32) if index % stride == 0 else None
        frames.append((index, np.array(pose), data.qpos[:7].copy(), cloud))
        return body_to_world(points, pose, height=float(qpos[2]))

    with patch.object(run_sim, "PolicyController", CaptureController), patch.object(
        run_sim, "body_points_to_world", capture_cloud
    ):
        result = (_run_flush_navigation(steps, None) if scene == "slope"
                  else run_sim.run("slope" if scene == "stock-slope" else scene, steps, verbose=False))
    if not frames or len(frames) != result["steps"]:
        raise RuntimeError("Expected one captured camera pose per tick")
    return result, frames


def capture_stock_trace(path: Path, steps: int, stride: int) -> tuple[dict, list[tuple]]:
    """Reconstruct a saved stock-slope trajectory and verify every recorded pose."""
    from terrain_nav.adapters.sim_mujoco.controller import reset_for_policy
    from terrain_nav.adapters.sim_mujoco.model import DepthCamera
    from terrain_nav.adapters.sim_mujoco.scenarios import compile_scene
    from terrain_nav.core.perception.depth import backproject, optical_to_body

    with path.open(encoding="utf-8") as stream:
        records = [json.loads(line) for line in stream]
    ticks = [record for record in records if record.get("event") == "tick"][:steps]
    if not ticks or not any(record.get("event") == "run_result" and record.get("scene") == "slope"
                            for record in records):
        raise ValueError("Expected a stock-slope navigation trace with ticks and a run result")
    model, data = compile_scene("slope")
    reset_for_policy(model, data)
    controller = PolicyController(model, data)
    camera = DepthCamera(model, width=320, height=240)
    frames = []
    try:
        intrinsics = camera.intrinsics()
        for index, tick in enumerate(ticks):
            if tick["step"] != index:
                raise ValueError("Trace must start at tick 0 and have no missing ticks")
            pose = run_sim.robot_pose(data)
            np.testing.assert_allclose(pose, tick["pose"], rtol=0, atol=1e-8,
                                       err_msg=f"Recorded motion diverged at tick {index}")
            cloud = None
            if index % stride == 0:
                optical = backproject(camera.render_depth(data), intrinsics, min_range=0.25, max_range=5.0)
                cloud = optical_to_body(optical, run_sim.CAMERA_T)
            frames.append((index, pose, data.qpos[:7].copy(), cloud))
            command = tick["command"]
            velocities = (tuple(command[key] for key in ("vx", "vy", "wz"))
                          if command else (0.0, 0.0, 0.0))
            controller.set_command(*velocities)
            controller.step()
    finally:
        camera.close()
    return {"steps": len(ticks), "source_trace": str(path), "pose_replay_verified": True,
            "last_recorded_pose": ticks[-1]["pose"]}, frames


def replay_stairs(frames: list[tuple]) -> list[dict]:
    from terrain_nav.tools.probe_staircase import _scan_estimated_direction

    history = []
    rows = []
    for index, pose, qpos, cloud in frames:
        if cloud is None:
            continue
        world = cloud @ quat_to_matrix(qpos[3:7]).T + qpos[:3]
        views = [world]
        last_xy = pose[:2]
        # Use distinct recent viewpoints, not four copies of a stationary frame.
        for old_index, old_xy, old_cloud in reversed(history):
            if index - old_index > 125:
                break
            if np.linalg.norm(last_xy - old_xy) >= 0.15:
                views.append(old_cloud)
                last_xy = old_xy
                if len(views) == 4:
                    break
        rows.append({"tick": index, "pose": pose.tolist(),
                     "single": _scan_estimated_direction(world, pose),
                     "union": _scan_estimated_direction(np.concatenate(views), pose),
                     "view_count": len(views)})
        history.append((index, pose[:2], world))
    return rows


def replay(frames: list[tuple], use_full_attitude: bool,
           target_xy: tuple[float, float] = MAP_TARGETS["slope"],
           query_stride: int = 10, include_profiles: bool = False) -> list[dict]:
    pipeline = NavigationPipeline(goal_xy=np.array([4.0, 0.0]), cfg=run_sim.PIPE_CFG)
    observations = []
    for index, pose, qpos, cloud in frames:
        now = index * 20_000_000
        ground = float(qpos[2]) - 0.39
        pipeline._seed_under_robot(pose, ground, now)
        if cloud is not None:
            world = (cloud @ quat_to_matrix(qpos[3:7]).T + qpos[:3]
                     if use_full_attitude else body_to_world(cloud, pose, height=float(qpos[2])))
            pipeline._update_maps(world, now, np.array([pose[0], pose[1], ground + 0.40]), ground)
        if index % query_stride:
            continue
        result = pipeline.trav.compute(pipeline.elev, now)
        pipeline._clearance = pipeline._clearance_map()
        cost, clearance_blocked = pipeline._apply_clearance_to_cost(result.cost, return_blocked=True)
        _, free = pipeline._apply_support(cost, result.lethal, clearance_blocked, pose)
        ahead = free_run_ahead(free, pipeline.elev.origin, pipeline.elev.params.resolution,
                               pose[:2], pose[2])
        row, col = pipeline.elev.world_to_cell([target_xy])[0]
        elev = pipeline.elev
        height = elev.h[row, col]
        slope = result.slope_deg[row, col]
        rise = result.step_rise[row, col]
        drop = result.step_drop[row, col]
        known = elev.known_mask(now)
        observation = {
            "tick": index, "x": float(pose[0]), "free_ahead": ahead,
            "target_height": float(height) if np.isfinite(height) else None,
            "target_known": bool(known[row, col]),
            "target_clearance_blocked": bool(clearance_blocked[row, col]),
            "target_lethal": bool(result.lethal[row, col]),
            "target_free": bool(free[row, col]),
            "target_slope_deg": float(slope) if np.isfinite(slope) else None,
            "target_rise": float(rise) if np.isfinite(rise) else None,
            "target_drop": float(drop) if np.isfinite(drop) else None,
        }
        if include_profiles:
            profiles = []
            for offset_y in (-1, 0, 1):
                cells = np.column_stack((row + np.arange(-5, 6), np.full(11, col + offset_y)))
                heights = elev.h[cells[:, 0], cells[:, 1]]
                valid = known[cells[:, 0], cells[:, 1]] & np.isfinite(heights)
                profiles.append({
                    "x": elev.cell_to_world(cells)[:, 0].tolist(),
                    "height": [float(h) if ok else None for h, ok in zip(heights, valid)],
                    "valid": valid.tolist(),
                })
            observation["lateral_profiles"] = profiles
        observations.append(observation)
    return observations


def check_geometry() -> list[dict]:
    import mujoco

    from terrain_nav.adapters.sim_mujoco.controller import reset_for_policy
    from terrain_nav.adapters.sim_mujoco.model import CAMERA_NAME
    from terrain_nav.adapters.sim_mujoco.scenarios import compile_scene
    from terrain_nav.core.perception.depth import optical_to_body

    model, data = compile_scene("flat")
    camera = model.camera(CAMERA_NAME).id
    # Axes in the optical frame: right +x, down +y, forward +z.
    optical = np.array([[0.0, 0.0, 0.7], [0.1, 0.0, 0.7], [-0.1, 0.0, 0.7], [0., 0.1, 0.7]])
    body = optical_to_body(optical, run_sim.CAMERA_T)
    summary = []
    for angles in ((0, 0, 0), (0, 0, 25), (0, -12, 25), (8, -12, 25)):
        reset_for_policy(model, data, xy=(0.31, -0.12))
        quaternion = np.zeros(4)
        mujoco.mju_euler2Quat(quaternion, np.deg2rad(angles), "XYZ")
        data.qpos[3:7] = quaternion
        mujoco.mj_forward(model, data)
        position, rotation = data.qpos[:3], quat_to_matrix(data.qpos[3:7])
        pose = run_sim.robot_pose(data)
        # Exercise the actual navigation entry, not an inlined copy of its math.
        full = run_sim.body_points_to_world(body, data.qpos[:7])
        camera_rotation = data.cam_xmat[camera].reshape(3, 3)
        reference = (optical * [1.0, -1.0, -1.0]) @ camera_rotation.T + data.cam_xpos[camera]
        yaw = body_to_world(body, pose, height=float(position[2]))
        np.testing.assert_allclose(full, reference, rtol=0.0, atol=1e-10)
        np.testing.assert_allclose((full - position) @ rotation, body, rtol=0.0, atol=1e-10)
        # Use MuJoCo's camera transform as an independent optical reference.
        ground = np.array([[position[0] + 0.6, position[1], 0.0]])
        ground_optical = ((ground - data.cam_xpos[camera]) @ camera_rotation) * [1.0, -1.0, -1.0]
        assert ground_optical[0, 2] > 0.0
        ground_body = optical_to_body(ground_optical, run_sim.CAMERA_T)
        ground_world = run_sim.body_points_to_world(ground_body, data.qpos[:7])
        ground_error = float(np.max(abs(ground_world - ground)))
        np.testing.assert_allclose(ground_world, ground, rtol=0.0, atol=1e-10)
        if angles[:2] == (0, 0):
            np.testing.assert_allclose(yaw, full, rtol=0.0, atol=1e-10)
        summary.append({"angles_deg": angles, "full_max_error_m": float(np.max(abs(full - reference))),
                        "yaw_max_error_m": float(np.max(abs(yaw - reference))),
                        "ground_max_error_m": ground_error})
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", choices=MAP_TARGETS, default="slope")
    parser.add_argument("--compare-maps", action="store_true",
                        help="replay map masks for stairs instead of raw depth plateau candidates")
    parser.add_argument("--recorded-stock-trace", type=Path,
                        help="reconstruct recorded stock-slope commands instead of running navigation")
    parser.add_argument("--geometry-check", action="store_true")
    parser.add_argument("--steps", type=int, default=930)
    parser.add_argument("--stride", type=int, default=5)
    parser.add_argument("--query-stride", type=int, default=10)
    parser.add_argument("--profiles", action="store_true",
                        help="record raw, known height profiles around the diagnostic target")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.geometry_check:
        print(json.dumps(check_geometry()))
        return
    if min(args.steps, args.stride, args.query_stride) < 1 or args.output is None or args.output.exists():
        parser.error("positive steps/strides and a new output file are required")
    if args.recorded_stock_trace is not None:
        if args.scene != "stock-slope":
            parser.error("--recorded-stock-trace requires --scene stock-slope")
        live, frames = capture_stock_trace(args.recorded_stock_trace, args.steps, args.stride)
    else:
        live, frames = capture(args.steps, args.stride, args.scene)
    print(json.dumps({"live": live, "sampled_clouds": sum(frame[3] is not None for frame in frames)}),
          flush=True)
    if args.scene == "stairs" and not args.compare_maps:
        payload = {"live": live, "stride": args.stride, "stairs": replay_stairs(frames)}
        last = {"stairs_last": payload["stairs"][-1]}
    else:
        target = MAP_TARGETS[args.scene]
        yaw = replay(frames, use_full_attitude=False, target_xy=target,
                     query_stride=args.query_stride, include_profiles=args.profiles)
        full = replay(frames, use_full_attitude=True, target_xy=target,
                      query_stride=args.query_stride, include_profiles=args.profiles)
        payload = {"live": live, "stride": args.stride, "diagnostic_scene": args.scene,
                   "query_stride": args.query_stride, "target_xy": target, "yaw": yaw, "full_attitude": full}
        last = {"yaw_last": yaw[-1], "full_last": full[-1]}
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(payload, stream)
    print(json.dumps(last), flush=True)


if __name__ == "__main__":
    main()
