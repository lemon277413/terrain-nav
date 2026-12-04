"""Audit paths attached to emitted MuJoCo commands on frozen map snapshots."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from unittest.mock import patch

import numpy as np
import mujoco

from terrain_nav.adapters.sim_mujoco.controller import CONTROL_DECIMATION, PolicyController
from terrain_nav.core.pipeline import NavigationPipeline
from terrain_nav.core.planning.speed_profile import d_brake
from terrain_nav.sim import run_sim


def first_pose_failure(pipe, clearance, free, pose):
    xy, yaw = pose[:2], pose[2]
    center = pipe._world_to_elev_rc(xy)[0]
    rc = pipe._world_to_occ_rc(xy)[0]
    footprint = pipe.footprint.cells(rc, yaw)
    values, inside = pipe.footprint._lookup(clearance, footprint)
    center_free = bool(np.all(center >= 0) and np.all(center < free.shape) and free[tuple(center)])
    low = np.isfinite(values) & (values < 0.60)
    unknown = inside & ~np.isfinite(values)
    if center_free and not low.any() and not unknown.any() and inside.all():
        return None
    return {"center_free": center_free, "low": int(low.sum()),
            "unknown": int(unknown.sum()), "outside": int((~inside).sum()),
            "sample_xy": xy.tolist(), "pose_rc": rc.tolist(),
            "low_cells": footprint[low].tolist(), "unknown_cells": footprint[unknown].tolist()}


def inspect_prefix(pipe, plan, pose, clearance, free, command):
    path = np.asarray(plan.waypoints[:, :2])
    yaws = pipe._path_yaws(path)
    delta = np.diff(path, axis=0)
    lengths = np.linalg.norm(delta, axis=1)
    t = np.clip(np.divide(np.sum((pose[:2] - path[:-1]) * delta, axis=1), lengths**2,
                          out=np.zeros_like(lengths), where=lengths > 0), 0, 1)
    # Start with the actual pose, then join the closest forward path segment.
    candidates = path[:-1] + t[:, None] * delta
    near = int(np.argmin(np.linalg.norm(candidates - pose[:2], axis=1)))
    anchors = np.vstack((pose[:2], candidates[near], path[near + 1:]))
    headings = np.r_[pose[2], yaws[near], yaws[near + 1:]]
    distance = 0.0
    failure = None
    for a, b, yaw0, yaw1 in zip(anchors, anchors[1:], headings, headings[1:]):
        length = float(np.linalg.norm(b - a))
        turn = float(np.arctan2(np.sin(yaw1 - yaw0), np.cos(yaw1 - yaw0)))
        n = max(1, int(np.ceil(length / 0.02)), int(np.ceil(abs(turn) / np.deg2rad(5))))
        for fraction in np.linspace(0, 1, n + 1):
            xy = a + fraction * (b - a)
            yaw = yaw0 + fraction * turn
            failure = first_pose_failure(pipe, clearance, free, np.r_[xy, yaw])
            if failure:
                failure["arc_m"] = distance + float(fraction) * length
                break
            certified = distance + float(fraction) * length
        if failure:
            break
        distance += length
    prefix = 0.0 if failure and failure["arc_m"] == 0 else (certified if failure else distance)
    brake = float(d_brake(np.array([max(0., command.vx)]), pipe.follower.speed)[0])
    whole_ok = pipe.footprint.sweep_free(clearance, pipe._world_to_occ_rc(path), yaws, height=.60)
    return {"vx": float(command.vx), "wz": float(command.wz), "stock_sweep_ok": bool(whole_ok),
            "prefix_m": prefix, "brake_m_from_cmd": brake, "prefix_fits_brake": prefix >= brake,
            "failure": failure}


def replay_zero_command(pipe, model, source, previous_action, command, clearance, free, hold_s):
    """Hold the emitted command briefly, then observe zero-command response."""
    data = mujoco.MjData(model)
    mujoco.mj_copyData(data, model, source)
    controller = PolicyController(model, data)
    controller.previous_action = previous_action.copy()
    old_pose = run_sim.robot_pose(data)
    distance = 0.0
    travel_during_hold = 0.0
    failure = first_pose_failure(pipe, clearance, free, old_pose)
    if failure:
        failure["time_s"] = 0.0
    trace = []
    dt = float(model.opt.timestep)
    tick_dt = dt * CONTROL_DECIMATION
    hold_ticks = round(hold_s / tick_dt)
    for index in range(round(2.0 / tick_dt)):
        holding = index < hold_ticks
        controller.set_command(*(command if holding else (0., 0., 0.)))
        action = controller.policy_action()
        for sub in range(CONTROL_DECIMATION):
            data.ctrl[:] = controller.pd_torque(action)
            mujoco.mj_step(model, data)
            pose = run_sim.robot_pose(data)
            travel = float(np.linalg.norm(pose[:2] - old_pose[:2]))
            distance += travel
            if holding:
                travel_during_hold += travel
            old_pose = pose
            elapsed = (index * CONTROL_DECIMATION + sub + 1) * dt
            speed = float(np.linalg.norm(data.qvel[:2]))
            trace.append([elapsed, *pose.tolist(), speed, float(data.qpos[2])])
            if failure is None:
                failure = first_pose_failure(pipe, clearance, free, pose)
                if failure:
                    failure["time_s"] = elapsed
    late = trace[-round(0.5 / dt):]
    return {"hold_s": hold_ticks * tick_dt, "travel_m": distance,
            "travel_during_hold_m": travel_during_hold,
            "travel_after_zero_m": distance - travel_during_hold, "map_failure": failure,
            "last_half_second_max_speed": max(r[4] for r in late),
            "last_half_second_max_yaw_span_rad": float(np.ptp(np.unwrap([r[3] for r in late]))),
            "min_body_z": min(r[5] for r in trace),
            "sample_fields": ["elapsed_s", "x", "y", "yaw", "world_speed", "body_z"],
            "trace": trace}


def predict_hold(pipe, clearance, free, pose, velocity_xy, command, horizon_s, braking=False):
    """Predict hold and, optionally, a fixed-deceleration stop on the frozen map."""
    step = 0.005
    yaw = float(pose[2])
    basis = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
    observed_local = basis.T @ velocity_xy
    models = {
        "straight_measured": (observed_local, 0.0),
        "turn_measured": (observed_local, float(command.wz)),
        "turn_command": (np.array([command.vx, command.vy]), float(command.wz)),
    }
    outcomes = {}
    for name, (velocity, wz) in models.items():
        xy = pose[:2].copy()
        heading = yaw
        hold_ticks = round(horizon_s / step)
        speed = float(np.linalg.norm(velocity))
        decel = pipe.follower.speed.a_dec
        stop_ticks = int(np.ceil(speed / (decel * step))) if braking else 0
        failure = first_pose_failure(pipe, clearance, free, pose)
        if failure:
            failure["time_s"] = 0.0
        for i in range(1, hold_ticks + stop_ticks + 1):
            if failure:
                break
            extra = max(0, i - hold_ticks)
            rate = wz if extra == 0 else 0.0
            scale = max(0.0, 1.0 - decel * (extra - 0.5) * step / speed) if extra and speed else 1.0
            mid_yaw = heading + 0.5 * step * rate
            c, s = np.cos(mid_yaw), np.sin(mid_yaw)
            xy += step * scale * (np.array([[c, -s], [s, c]]) @ velocity)
            heading += step * rate
            failure = first_pose_failure(pipe, clearance, free, np.r_[xy, heading])
            if failure:
                failure["time_s"] = i * step
        outcomes[name] = failure
    return outcomes


def predict_sampled_stop(pipe, clearance, free, pose, velocity_xy, command, horizon_s):
    """Sample a small set of empirical motion profiles; this is not a bound."""
    step = 0.005
    start_yaw = float(pose[2])
    start_speed = float(np.linalg.norm(velocity_xy))
    if start_speed < 1e-6:
        return {"evaluated": False, "evaluated_profiles": 0,
                "reason": "no_measured_travel_direction", "failure": None}
    slip = float(np.arctan2(velocity_xy[1], velocity_xy[0]) - start_yaw)
    hold_steps = round(horizon_s / step)
    drift_steps = round(0.4 / step)
    decel = 0.8
    profiles = 0
    earliest = None
    for gain in (0.0, 0.26):
        cutoff_speed = start_speed + gain
        braking_steps = int(np.ceil(cutoff_speed / (decel * step)))
        for drift in (-0.10, 0.0, 0.10):
            profiles += 1
            heading = start_yaw
            xy = pose[:2].copy()
            failure = first_pose_failure(pipe, clearance, free, pose)
            if failure:
                failure["time_s"] = 0.0
            for index in range(1, hold_steps + max(braking_steps, drift_steps) + 1):
                if failure:
                    break
                after = index - hold_steps
                if after <= 0:
                    speed = start_speed + gain * (index - 0.5) / max(hold_steps, 1)
                    yaw_rate = float(command.wz)
                else:
                    speed = max(0.0, cutoff_speed - decel * (after - 0.5) * step)
                    yaw_rate = drift / 0.4 if after <= drift_steps else 0.0
                direction = heading + yaw_rate * step / 2 + slip
                xy += step * speed * np.array([np.cos(direction), np.sin(direction)])
                heading += yaw_rate * step
                failure = first_pose_failure(pipe, clearance, free, np.r_[xy, heading])
                if failure:
                    failure["time_s"] = index * step
            if failure and (earliest is None or failure["time_s"] < earliest["time_s"]):
                earliest = {**failure, "hold_speed_gain_mps": gain, "stop_yaw_drift_rad": drift}
    return {"evaluated": True, "evaluated_profiles": profiles, "failure": earliest}


def audit(scene: str, steps: int, stop_ticks: set[int],
          start_y: float = 0.0, start_yaw_deg: float = 0.0) -> dict:
    snapshots = []
    masks = {}
    tick = NavigationPipeline.tick
    support = NavigationPipeline._apply_support
    reset = run_sim.reset_for_policy
    controller = None

    class ObservedController(PolicyController):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            nonlocal controller
            controller = self

    def reset_with_offset(model, data):
        reset(model, data, xy=(0.0, start_y))
        if start_yaw_deg:
            angle = np.deg2rad(start_yaw_deg) / 2
            data.qpos[3:7] = [np.cos(angle), 0.0, 0.0, np.sin(angle)]
            mujoco.mj_forward(model, data)

    def track_support(self, *args, **kwargs):
        result = support(self, *args, **kwargs)
        masks[id(self)] = result[1]
        return result

    def track_tick(self, now_ns, pose_xyyaw, *args, **kwargs):
        out = tick(self, now_ns, pose_xyyaw, *args, **kwargs)
        if (out.command is not None and out.plan is not None
                and self._clearance is not None and len(out.plan.waypoints) >= 2):
            if out.command.plan_id != out.plan.plan_id:
                raise RuntimeError("Command and plan IDs differ")
            data = controller.data
            clone = None
            if now_ns // 20_000_000 in stop_ticks:
                clone = mujoco.MjData(controller.model)
                mujoco.mj_copyData(clone, controller.model, data)
            snapshots.append((self, now_ns, out, np.array(pose_xyyaw), self._clearance, masks[id(self)],
                              data.qvel[:2].copy(), clone,
                              None if clone is None else controller.previous_action.copy()))
        return out

    with patch.object(NavigationPipeline, "tick", track_tick), patch.object(
        NavigationPipeline, "_apply_support", track_support
    ), patch.object(
        run_sim, "PolicyController", ObservedController
    ), patch.object(
        run_sim, "reset_for_policy", reset_with_offset
    ):
        result = run_sim.run(scene, steps, verbose=False)
    rows = []
    for pipe, now_ns, out, pose, clearance, free, velocity, clone, previous in snapshots:
        row = inspect_prefix(pipe, out.plan, pose, clearance, free, out.command)
        row.update(tick=now_ns // 20_000_000, plan_id=int(out.plan.plan_id), pose=pose.tolist())
        speed = float(np.linalg.norm(velocity))
        measured_brake = float(d_brake(np.array([speed]), pipe.follower.speed)[0])
        row.update(world_speed=speed, brake_m_from_measured_speed=measured_brake,
                   prefix_fits_measured_brake=row["prefix_m"] >= measured_brake)
        if clone is not None:
            cmd = out.command
            row["hold_predictions"] = predict_hold(pipe, clearance, free, pose, velocity,
                                                   cmd, pipe.follower.speed.t_lat)
            row["stop_predictions"] = predict_hold(pipe, clearance, free, pose, velocity, cmd,
                                                    pipe.follower.speed.t_lat, braking=True)
            row["sampled_stop_prediction"] = predict_sampled_stop(
                pipe, clearance, free, pose, velocity, cmd, pipe.follower.speed.t_lat
            )
            branch_args = (pipe, controller.model, clone, previous, (cmd.vx, cmd.vy, cmd.wz),
                           clearance, free)
            row["zero_command_immediate"] = replay_zero_command(*branch_args, hold_s=0.0)
            row["zero_command_replay"] = replay_zero_command(*branch_args, hold_s=pipe.follower.speed.t_lat)
        rows.append(row)
    return {"result": result, "start_y": start_y, "start_yaw_deg": start_yaw_deg, "rows": rows}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenes", nargs="+", default=["flat", "slope", "stairs"])
    parser.add_argument("--steps", type=int, default=100)
    parser.add_argument("--stop-ticks", nargs="*", type=int, default=[])
    parser.add_argument("--approach", nargs=2, metavar=("START_Y", "YAW_DEG"), type=float,
                        action="append", help="repeat for distinct initial poses")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists() or args.steps < 1:
        parser.error("use a new output path and positive step count")
    if args.approach:
        result = {f"{scene}:{y:+.2f}:{yaw:+.1f}": audit(scene, args.steps, set(args.stop_ticks), y, yaw)
                  for scene in args.scenes for y, yaw in args.approach}
    else:
        result = {scene: audit(scene, args.steps, set(args.stop_ticks)) for scene in args.scenes}
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, allow_nan=False)


if __name__ == "__main__":
    main()
