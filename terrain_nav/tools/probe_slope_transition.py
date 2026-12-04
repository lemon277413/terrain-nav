"""Compare stock and flush ramp toes with the existing MuJoCo controller."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from terrain_nav.adapters.sim_mujoco.controller import (
    ACTION_SCALE,
    CONTROL_DECIMATION,
    DEFAULT_ANGLES,
    INIT_BASE_HEIGHT,
    PolicyController,
    TAU_LIMIT,
    quat_to_matrix,
    reset_for_policy,
)
from terrain_nav.adapters.sim_mujoco.scenarios import SceneParams, _box, build_spec


CASES = {
    "flat-08": (0.0, False, 0.8),
    "flush9-08": (9.0, True, 0.8),
    "flush12-08": (12.0, True, 0.8),
    "stock12-08": (12.0, False, 0.8),
    "flush12-05": (12.0, True, 0.5),
    "stock12-05": (12.0, False, 0.5),
}
SCAN_SPEEDS = (0.50, 0.55, 0.60, 0.65, 0.70, 0.75, 0.80)


def _audit_step(controller, ramp_id, feet, normal):
    """Run the production policy/PD loop and sample each physics substep."""
    model, data = controller.model, controller.data
    action = controller.policy_action()
    jac = np.zeros((3, model.nv))
    force = np.zeros(6)
    substeps = []
    for _ in range(CONTROL_DECIMATION):
        data.ctrl[:] = controller.pd_torque(action)
        at_limit = int(np.count_nonzero(np.abs(data.ctrl) >= TAU_LIMIT))
        mujoco.mj_step(model, data)
        loaded_feet = {}
        for index in range(data.ncon):
            contact = data.contact[index]
            g1, g2 = contact.geom
            foot = g2 if g1 == ramp_id else g1 if g2 == ramp_id else None
            if foot not in feet or abs(contact.frame[:3] @ normal) < 0.95:
                continue
            mujoco.mj_contactForce(model, data, index, force)
            if force[0] <= 1.0:
                continue
            mujoco.mj_jac(model, data, jac, None, contact.pos, int(model.geom_bodyid[foot]))
            velocity = jac @ data.qvel
            tangent_speed = np.linalg.norm(velocity - normal * (velocity @ normal))
            loaded_feet[feet[foot]] = [float(force[0]), float(tangent_speed)]
        substeps.append([float(data.time), at_limit, loaded_feet])
    return action, substeps


def _compile_probe_scene(params: SceneParams, flush: bool, audit: bool,
                         platform_length: float = 0.0):
    angle = params.slope_deg
    spec = build_spec("slope" if angle else "flat", params)
    toe = np.array([params.start_x, 0.0, 0.0])
    if angle:
        ramp = spec.worldbody.geoms[-1]
        if audit:
            ramp.name = "probe_ramp"
        expected_size = (params.slope_length / 2, params.slope_width / 2, 0.02)
        if ramp.type != mujoco.mjtGeom.mjGEOM_BOX or not np.allclose(ramp.size, expected_size):
            raise RuntimeError("Stock ramp geometry changed; recheck the slope probe")
        edge = quat_to_matrix(ramp.quat) @ np.array([-ramp.size[0], 0.0, ramp.size[2]])
        if flush:
            ramp.pos = (ramp.pos - np.array([0.0, 0.0, (ramp.pos + edge)[2]])).tolist()
        toe = ramp.pos + edge
        if platform_length > 0:
            rotation = quat_to_matrix(ramp.quat)
            crest = ramp.pos + rotation @ np.array([ramp.size[0], 0.0, ramp.size[2]])
            half_length = platform_length / 2
            half_height = crest[2] / 2
            _box(spec, (crest[0] + half_length, 0.0, half_height),
                 (half_length, params.slope_width / 2, half_height))

    model = spec.compile()
    model.opt.timestep = 0.005
    data = mujoco.MjData(model)
    return model, data, toe


def _setup_case(case, audit, on_slope):
    angle, flush, speed = CASES[case]
    params = SceneParams(slope_deg=angle)
    model, data, toe = _compile_probe_scene(params, flush, audit)
    reset_for_policy(model, data)
    pitch = np.deg2rad(angle)
    if on_slope:
        dx = 0.75
        data.qpos[:3] = [toe[0] + dx, 0.0, toe[2] + dx * np.tan(pitch) + INIT_BASE_HEIGHT / np.cos(pitch)]
        data.qpos[3:7] = [np.cos(pitch / 2), 0.0, -np.sin(pitch / 2), 0.0]
        mujoco.mj_forward(model, data)
    controller = PolicyController(model, data)
    return controller, params, toe, pitch, speed


def _audit_geometry(model, pitch):
    ramp_id = model.geom("probe_ramp").id
    normal = np.array([-np.sin(pitch), 0.0, np.cos(pitch)])
    feet = {
        i: model.body(int(body)).name
        for i, body in enumerate(model.geom_bodyid)
        if model.geom_type[i] == mujoco.mjtGeom.mjGEOM_SPHERE
        and model.body(int(body)).name.endswith("_calf")
    }
    if len(feet) != 4:
        raise RuntimeError("Expected the four stock foot contact spheres")
    return ramp_id, feet, normal


def _set_probe_command(controller, speed):
    rotation = quat_to_matrix(controller.data.qpos[3:7])
    yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
    controller.set_command(speed, 0.0, float(np.clip(-2.0 * yaw, -0.9, 0.9)))


def run_case(case: str, *, audit: bool = False, on_slope: bool = False,
             speed_override: float | None = None) -> dict:
    controller, params, toe, pitch, speed = _setup_case(case, audit, on_slope)
    model, data = controller.model, controller.data
    angle, flush, _ = CASES[case]
    if speed_override is not None:
        speed = speed_override
    start_xyz = data.qpos[:3].tolist()
    if audit:
        geometry = _audit_geometry(model, pitch)
    dt = float(model.opt.timestep) * CONTROL_DECIMATION
    samples = []
    physics = []
    attitude = []
    gait = []
    for _ in range(round(10.0 / dt)):
        _set_probe_command(controller, speed)
        if audit:
            action, substeps = _audit_step(controller, *geometry)
            physics.extend(substeps)
            targets = action * ACTION_SCALE + DEFAULT_ANGLES
            gait.append([float(data.time), action.tolist(), targets.tolist(), data.qpos[7:19].tolist()])
        else:
            controller.step()
        rotation = quat_to_matrix(data.qpos[3:7])
        body_vx = (rotation.T @ data.qvel[:3])[0]
        if audit:
            attitude.append(np.rad2deg([
                np.arctan2(rotation[2, 1], rotation[2, 2]),
                np.arcsin(np.clip(-rotation[2, 0], -1.0, 1.0)),
                np.arctan2(rotation[1, 0], rotation[0, 0]),
            ]).tolist())
        samples.append([float(data.time), *data.qpos[:3], body_vx, *controller.command])

    t, x, y, z, vx, *_ = np.asarray(samples).T
    entry = (x >= toe[0] - 0.4) & (x <= toe[0] + 0.5)
    passed_toe = np.flatnonzero((x >= toe[0] + 0.25) & (np.abs(y) <= params.slope_width / 2))
    crest_x = toe[0] + params.slope_length * np.cos(np.deg2rad(angle))
    crest = np.flatnonzero(x >= crest_x)
    exits = np.flatnonzero((x >= toe[0]) & (np.abs(y) > params.slope_width / 2))
    # A crest-X crossing after a lateral exit does not prove ascent on the ramp.
    in_bounds_crest = bool(
        angle and passed_toe.size and crest.size and passed_toe[0] <= crest[0]
        and (not exits.size or exits[0] > crest[0])
    )
    tail = round(1.0 / dt)
    result = {
        "case": case,
        "slope_deg": angle,
        "flush": flush,
        "command_vx": float(controller.command[0]),
        "toe_xyz": toe.tolist(),
        "crest_x": float(crest_x) if angle else None,
        "entered_in_bounds": bool(passed_toe.size) if angle else None,
        "first_crest_x_s": float(t[crest[0]]) if angle and crest.size else None,
        "first_lateral_exit_s": float(t[exits[0]]) if angle and exits.size else None,
        "in_bounds_crest": in_bounds_crest if angle else None,
        "end_x": float(x[-1]),
        "dx_last_1s": float(x[-1] - x[-tail - 1]),
        "mean_body_vx_last_1s": float(vx[-tail:].mean()),
        "min_entry_z": float(z[entry].min()) if entry.any() else None,
        "max_abs_y": float(np.abs(y).max()),
        "samples": np.asarray(samples).tolist(),
    }
    if audit:
        result.update(start="on_slope" if on_slope else "flat", start_xyz=start_xyz,
                      physics=physics, attitude_deg=attitude, gait=gait,
                      physics_fields=["t", "actuators_at_ctrl_cap", "loaded_top_feet"],
                      loaded_foot_fields=["normal_force_N", "surface_tangent_speed_mps"],
                      attitude_fields=["roll", "pitch", "yaw"],
                      gait_fields=["t_end", "clipped_policy_action", "target_rad", "measured_rad"],
                      joint_names=[model.joint(i).name for i in range(1, model.njnt)])
    return result


def _run_speed_branch(source, geometry, speed):
    model = source.model
    data = mujoco.MjData(model)
    mujoco.mj_copyData(data, model, source.data)
    controller = PolicyController(model, data)
    controller.previous_action = source.previous_action.copy()
    controller.command = source.command.copy()
    dt = float(model.opt.timestep) * CONTROL_DECIMATION
    rows = []
    physics = []
    start_time, start_x = float(data.time), float(data.qpos[0])
    for _ in range(round(4.0 / dt)):
        _set_probe_command(controller, speed)
        action, substeps = _audit_step(controller, *geometry)
        physics.extend(substeps)
        rows.append([float(data.time) - start_time, *data.qpos[:3], *controller.command,
                     action.tolist(), data.qpos[7:19].tolist()])
    tail_index = round(3.0 / dt) - 1
    return {
        "speed": speed,
        "dx_4s": float(data.qpos[0] - start_x),
        "dx_last_1s": float(data.qpos[0] - rows[tail_index][1]),
        "samples": rows,
        "physics": physics,
    }


def run_speed_forks(targets: tuple[float, ...] = (0.5,)) -> list[dict]:
    source, params, toe, pitch, _ = _setup_case("flush12-08", True, True)
    geometry = _audit_geometry(source.model, pitch)
    dt = float(source.model.opt.timestep) * CONTROL_DECIMATION
    checkpoints = {round(seconds / dt) for seconds in (1.7, 1.8, 2.1)}
    crest = toe[0] + params.slope_length * np.cos(pitch)
    forks = []
    for step in range(1, max(checkpoints) + 1):
        _set_probe_command(source, 0.8)
        _, substeps = _audit_step(source, *geometry)
        if step not in checkpoints:
            continue
        hold = _run_speed_branch(source, geometry, 0.8)
        replay = _run_speed_branch(source, geometry, 0.8)
        if hold != replay:
            raise RuntimeError("Identical-speed branches did not replay exactly")
        for target in targets:
            drop = hold if target == 0.8 else _run_speed_branch(source, geometry, target)
            for branch in (hold, drop):
                if any(not (toe[0] < row[1] < crest and abs(row[2]) < params.slope_width / 2)
                       for row in branch["samples"]):
                    raise RuntimeError("Branch exited the slope corridor during the comparison")
            forks.append({
                "fork_t": float(source.data.time),
                "fork_xyz": source.data.qpos[:3].tolist(),
                "loaded_feet": sorted(substeps[-1][2]),
                "replay_exact": True,
                "hold": hold,
                "drop": drop,
                "sample_fields": ["t_after_fork", "x", "y", "z", "cmd_vx", "cmd_vy", "cmd_wz",
                                  "clipped_policy_action", "measured_rad"],
                "physics_fields": ["t_sim", "actuators_at_ctrl_cap", "loaded_top_feet"],
            })
    return forks


def _run_flush_navigation(steps: int, output: Path | None, with_platform: bool = False) -> dict:
    from unittest.mock import patch

    from terrain_nav.sim import run_sim

    def compile_flush(scene):
        if scene != "slope":
            raise ValueError("The flush navigation probe only supports the slope scene")
        model, data, _ = _compile_probe_scene(SceneParams(slope_deg=12.0), True, False,
                                             platform_length=1.3 if with_platform else 0.0)
        return model, data

    with patch.object(run_sim, "compile_scene", compile_flush):
        return run_sim.run("slope", steps, verbose=False, diagnostics_jsonl=output)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=CASES, action="append")
    parser.add_argument("--case-speed", type=float, choices=SCAN_SPEEDS,
                        help="Override the command for explicitly selected cases")
    parser.add_argument("--compare-starts", action="store_true",
                        help="Compare approach vs slope starts on the flush 12-degree ramp")
    parser.add_argument("--fork-speed", action="store_true",
                        help="Fork an established uphill gait and lower the forward command")
    parser.add_argument("--nav-flush-steps", type=int,
                        help="Run the full navigation pipeline with an in-memory flush ramp")
    parser.add_argument("--nav-platform", action="store_true",
                        help="Add a level landing past the crest in the flush navigation probe")
    parser.add_argument("--fork-target", type=float, action="append",
                        choices=SCAN_SPEEDS,
                        help="Repeatable branch command for --fork-speed (default: 0.50)")
    parser.add_argument("--output", type=Path, help="New JSONL file with summary and time series")
    args = parser.parse_args()
    if args.output is not None and args.output.exists():
        parser.error("--output must name a new file")
    if args.nav_platform and args.nav_flush_steps is None:
        parser.error("--nav-platform requires --nav-flush-steps")
    if args.nav_flush_steps is not None:
        other_mode = args.case or args.case_speed is not None or args.compare_starts or args.fork_speed or args.fork_target
        if args.nav_flush_steps < 1 or other_mode:
            parser.error("--nav-flush-steps requires a positive step count and no other probe mode")
        print(json.dumps(_run_flush_navigation(args.nav_flush_steps, args.output, args.nav_platform)))
        return
    if args.fork_target and not args.fork_speed:
        parser.error("--fork-target requires --fork-speed")
    if args.case_speed is not None and (not args.case or args.compare_starts or args.fork_speed):
        parser.error("--case-speed requires --case and no other probe mode")
    if args.fork_speed:
        if args.case or args.compare_starts:
            parser.error("--fork-speed selects its own cases")
        forks = run_speed_forks(tuple(args.fork_target or [0.5]))
        for fork in forks:
            print(json.dumps({
                "fork_t": fork["fork_t"], "fork_xyz": fork["fork_xyz"],
                "loaded_feet": fork["loaded_feet"], "replay_exact": fork["replay_exact"],
                **{name: {k: fork[name][k] for k in ("speed", "dx_4s", "dx_last_1s")}
                   for name in ("hold", "drop")},
            }))
        if args.output is not None:
            with args.output.open("x", encoding="utf-8") as stream:
                for fork in forks:
                    stream.write(json.dumps(fork) + "\n")
        return
    if args.compare_starts:
        if args.case:
            parser.error("--compare-starts selects its own cases")
        results = [run_case(case, audit=True, on_slope=start)
                   for case in ("flush12-05", "flush12-08") for start in (False, True)]
    else:
        results = [run_case(case, speed_override=args.case_speed) for case in args.case or CASES]
    for row in results:
        print(json.dumps({key: value for key, value in row.items()
                          if key not in {"samples", "physics", "attitude_deg", "gait"}}))
    if args.output is not None:
        with args.output.open("x", encoding="utf-8") as stream:
            fields = ["t", "x", "y", "z", "body_vx", "cmd_vx", "cmd_vy", "cmd_wz"]
            for row in results:
                stream.write(json.dumps({**row, "sample_fields": fields}) + "\n")


if __name__ == "__main__":
    main()
