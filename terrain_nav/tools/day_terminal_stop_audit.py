"""Reconstruct a navigation trace and audit zero-command settling in MuJoCo."""

import argparse
import json
from pathlib import Path

import numpy as np
import mujoco

from terrain_nav.adapters.sim_mujoco.controller import CONTROL_DECIMATION, PolicyController, reset_for_policy
from terrain_nav.adapters.sim_mujoco.scenarios import SceneParams, compile_scene
from terrain_nav.sim.run_sim import robot_pose
from terrain_nav.tools.probe_slope_transition import _compile_probe_scene


def slope_contact_audit(model, data):
    ramp_ids = [i for i in range(model.ngeom) if model.geom_bodyid[i] == 0
                and model.geom_type[i] == mujoco.mjtGeom.mjGEOM_BOX
                and abs(data.geom_xmat[i].reshape(3, 3)[0, 2]) > 1e-6]
    if len(ramp_ids) != 1:
        raise RuntimeError("Expected exactly one stock slope box")
    ramp = model.geom(ramp_ids[0])
    matrix = data.geom_xmat[ramp.id].reshape(3, 3)
    edge = np.array([[-ramp.size[0], 0., ramp.size[2]], [ramp.size[0], 0., ramp.size[2]]])
    toe, crest = edge @ matrix.T + data.geom_xpos[ramp.id]
    feet = {i for i in range(model.ngeom) if model.geom_type[i] == mujoco.mjtGeom.mjGEOM_SPHERE
            and model.body(int(model.geom_bodyid[i])).name.endswith("_calf")}
    return {"toe": toe.tolist(), "crest": crest.tolist(), "half_width": float(ramp.size[1]),
            "ramp": ramp.id, "feet": feet, "max_supported_x": None, "first_side_exit_s": None}


def observe_slope(model, data, terrain):
    x, y, _ = data.qpos[:3]
    if terrain["toe"][0] <= x <= terrain["crest"][0] and abs(y) > terrain["half_width"]:
        if terrain["first_side_exit_s"] is None:
            terrain["first_side_exit_s"] = float(data.time)
    if abs(y) > terrain["half_width"]:
        return False
    force = np.zeros(6)
    normal = data.geom_xmat[terrain["ramp"]].reshape(3, 3)[:, 2]
    for i, contact in enumerate(data.contact[:data.ncon]):
        a, b = contact.geom
        foot = b if a == terrain["ramp"] else a if b == terrain["ramp"] else -1
        if foot not in terrain["feet"] or abs(contact.frame[:3] @ normal) < 0.95:
            continue
        mujoco.mj_contactForce(model, data, i, force)
        if force[0] > 1.0:
            previous = terrain["max_supported_x"]
            terrain["max_supported_x"] = float(x) if previous is None else max(previous, float(x))
            return True
    return False


def replay_and_stop(trace_path, goal, goal_yaw, slope_deg, platform_length=0.0,
                    compare_landing_stop=False, landing_hold_s=2.0):
    with trace_path.open(encoding="utf-8-sig") as stream:
        records = [json.loads(line) for line in stream]
    result = next(row for row in reversed(records) if row["event"] == "run_result")
    ticks = [row for row in records if row["event"] == "tick"]
    if not ticks or len(ticks) != result["steps"]:
        raise ValueError("Trace must contain every tick")
    scene = result["scene"]
    params = SceneParams(slope_deg=slope_deg) if scene == "slope" else None
    model, data = compile_scene(scene, params)
    reset_for_policy(model, data)
    ctrl = PolicyController(model, data)
    terrain = slope_contact_audit(model, data) if scene == "slope" else None
    for index, row in enumerate(ticks):
        if row["step"] != index:
            raise ValueError("Trace ticks must be contiguous from zero")
        np.testing.assert_allclose(robot_pose(data), row["pose"], atol=1e-8, rtol=0)
        np.testing.assert_allclose(data.qpos[2], row["body_z"], atol=1e-8, rtol=0)
        if terrain is not None:
            observe_slope(model, data, terrain)
        if result["reached"] and index == len(ticks) - 1:
            break
        cmd = row["command"]
        ctrl.set_command(*(tuple(cmd[key] for key in ("vx", "vy", "wz")) if cmd else (0., 0., 0.)))
        ctrl.step()
    np.testing.assert_allclose(robot_pose(data), result["final_pose"], atol=1e-8, rtol=0)
    summary = {"scene": result["scene"], "trace": str(trace_path),
               "reached": result["reached"], "replay_verified": True}
    if terrain is not None:
        summary["slope_run"] = {"slope_deg": slope_deg, **{k: v for k, v in terrain.items()
                                                         if k not in {"feet", "ramp"}}}
    if not result["reached"]:
        return {**summary, "settled": False, "settle_reason": "target_not_reached"}

    if terrain is not None and platform_length:
        control_model, control_data, control_ctrl = transfer_to_slope(params, model, data, ctrl, 0.)
        landing_model, landing_data, landing_ctrl = transfer_to_slope(params, model, data, ctrl, platform_length)
        waiting = transfer_to_slope(params, model, data, ctrl, platform_length) if compare_landing_stop else None
        control = observe_stop(control_model, control_data, control_ctrl, goal, goal_yaw,
                               slope_contact_audit(control_model, control_data))
        landing = observe_stop(landing_model, landing_data, landing_ctrl, goal, goal_yaw,
                               slope_contact_audit(landing_model, landing_data))
        original = observe_stop(model, data, ctrl, goal, goal_yaw, terrain)
        # Dynamics are checked separately from contacts, which mj_forward refreshes.
        np.testing.assert_allclose(np.asarray(control["samples"], float)[:, :9],
                                   np.asarray(original["samples"], float)[:, :9],
                                   atol=1e-8, rtol=0)
        output = {**summary, **original, "platform_length_m": platform_length,
                  "transfer_control_verified": True, "platform_stop": landing}
        if waiting is not None:
            cmd = ticks[-1]["command"]
            if cmd is None:
                raise ValueError("Entry trace must have a forward command for the landing experiment")
            output["supported_landing_stop"] = hold_until_landing(
                *waiting, goal, goal_yaw, cmd, landing_hold_s
            )
        return output
    return {**summary, **observe_stop(model, data, ctrl, goal, goal_yaw, terrain)}


def transfer_to_slope(params, old_model, old_data, source, platform_length):
    model, data, _ = _compile_probe_scene(params, flush=False, audit=False,
                                           platform_length=platform_length)
    spec = mujoco.mjtState.mjSTATE_INTEGRATION
    state = np.empty(mujoco.mj_stateSize(old_model, spec))
    if mujoco.mj_stateSize(model, spec) != len(state):
        raise RuntimeError("The diagnostic landing changed the integration state size")
    mujoco.mj_getState(old_model, old_data, state, spec)
    mujoco.mj_setState(model, data, state, spec)
    mujoco.mj_forward(model, data)
    np.testing.assert_array_equal(data.qpos, old_data.qpos)
    np.testing.assert_array_equal(data.qvel, old_data.qvel)
    ctrl = PolicyController(model, data)
    ctrl.previous_action = source.previous_action.copy()
    return model, data, ctrl


def loaded_platform_feet(model, data, platform, feet):
    force = np.zeros(6)
    loaded = set()
    for index, contact in enumerate(data.contact[:data.ncon]):
        a, b = contact.geom
        foot = b if a == platform else a if b == platform else -1
        if foot in feet and abs(contact.frame[2]) > 0.95:
            mujoco.mj_contactForce(model, data, index, force)
            if force[0] > 1.0:
                loaded.add(foot)
    return loaded


def hold_until_landing(model, data, ctrl, goal, goal_yaw, command, hold_s):
    """Use simulator contacts as an oracle to test the stop trigger in isolation."""
    terrain = slope_contact_audit(model, data)
    platforms = [index for index in range(model.ngeom) if model.geom_bodyid[index] == 0
                 and model.geom_type[index] == mujoco.mjtGeom.mjGEOM_BOX and index != terrain["ramp"]]
    if len(platforms) != 1:
        raise RuntimeError("Expected the diagnostic landing to be the only other world box")
    platform = platforms[0]
    last_contact = {}
    started = float(data.time)
    dt = model.opt.timestep * CONTROL_DECIMATION
    trigger = "timeout"
    trace = []
    for index in range(round(hold_s / dt)):
        ctrl.set_command(command["vx"], command["vy"], command["wz"])
        ctrl.step()
        elapsed = (index + 1) * dt
        for foot in loaded_platform_feet(model, data, platform, terrain["feet"]):
            last_contact[foot] = elapsed
        recent = sum(elapsed - timestamp <= 0.4 for timestamp in last_contact.values())
        x, y, yaw = robot_pose(data)
        trace.append([elapsed, x, y, yaw, recent])
        if abs(y) >= terrain["half_width"] or ctrl.tilt_deg() > 25.0:
            trigger = "side_or_tilt_abort"
            break
        if x >= terrain["crest"][0] and recent == len(terrain["feet"]):
            trigger = "platform_supported"
            break
    stop = observe_stop(model, data, ctrl, goal, goal_yaw, terrain, platform)
    supported_during_stop = stop["last_3s_min_loaded_platform_feet"] == len(terrain["feet"])
    return {**stop, "stop_trigger": trigger, "hold_s": float(data.time) - started - 8.0,
            "landing_and_settled": trigger == "platform_supported" and supported_during_stop
            and stop["settled"],
            "hold_sample_fields": ["time_s", "x", "y", "yaw", "recent_loaded_platform_feet"],
            "hold_trace": trace}


def observe_stop(model, data, ctrl, goal, goal_yaw, terrain, platform=None):
    tick_s = model.opt.timestep * CONTROL_DECIMATION
    start_pose = robot_pose(data)
    start_speed = float(np.linalg.norm(data.qvel[:2]))
    ctrl.set_command(0., 0., 0.)
    rows = []
    platform_loads = []
    for index in range(round(8 / tick_s)):
        ctrl.step()
        x, y, yaw = robot_pose(data)
        yaw_delta = float(np.arctan2(np.sin(yaw - goal_yaw), np.cos(yaw - goal_yaw)))
        pos_error = float(np.linalg.norm(np.array([x, y]) - goal))
        speed = float(np.linalg.norm(data.qvel[:2]))
        support = observe_slope(model, data, terrain) if terrain is not None else None
        if platform is not None:
            platform_loads.append(len(loaded_platform_feet(model, data, platform, terrain["feet"])))
        rows.append([(index + 1) * tick_s, x, y, yaw, pos_error, abs(yaw_delta), speed,
                     float(data.qpos[2]), ctrl.tilt_deg(), support])
    window = rows[-round(3 / tick_s):]
    pos = max(row[4] for row in window)
    yaw = max(row[5] for row in window)
    speed = max(row[6] for row in window)
    return {
        "entry_pose": start_pose.tolist(), "entry_speed_mps": start_speed,
        "final_pose": robot_pose(data).tolist(), "last_3s_max_position_error_m": pos,
        "last_3s_max_yaw_error_deg": float(np.rad2deg(yaw)), "last_3s_max_speed_mps": speed,
        "settled": pos < 0.15 and yaw < np.deg2rad(10) and speed < 0.05,
        "last_3s_max_tilt_deg": max(row[8] for row in window),
        "last_3s_ramp_supported_ticks": sum(row[9] is True for row in window) if terrain else None,
        "last_3s_min_loaded_platform_feet": min(platform_loads[-len(window):]) if platform_loads else None,
        "last_3s_max_loaded_platform_feet": max(platform_loads[-len(window):]) if platform_loads else None,
        "sample_fields": ["time_s", "x", "y", "yaw", "position_error", "yaw_error", "speed",
                          "body_z", "body_tilt_deg", "any_foot_loaded_on_ramp"],
        "samples": rows,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("traces", nargs="+", type=Path)
    parser.add_argument("--goal", nargs=2, type=float, default=[4., 0.])
    parser.add_argument("--goal-yaw-deg", type=float, default=0.)
    parser.add_argument("--slope-deg", type=float, default=12., help="geometry used by slope traces")
    parser.add_argument("--slope-platform", type=float, default=0.,
                        help="compare a diagnostic crest landing of this length after arrival")
    parser.add_argument("--compare-landing-stop", action="store_true",
                        help="also hold the last command until platform support or timeout")
    parser.add_argument("--landing-hold-s", type=float, default=2.0,
                        help="maximum command hold for the diagnostic support trigger")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("use a new output path")
    if args.slope_platform < 0:
        parser.error("slope platform length must be nonnegative")
    if args.compare_landing_stop and not args.slope_platform:
        parser.error("--compare-landing-stop requires --slope-platform")
    if not 0.02 <= args.landing_hold_s <= 8.0:
        parser.error("landing hold must be between 0.02 and 8 seconds")
    result = [replay_and_stop(path, np.array(args.goal), np.deg2rad(args.goal_yaw_deg), args.slope_deg,
                              args.slope_platform, args.compare_landing_stop, args.landing_hold_s)
              for path in args.traces]
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, allow_nan=False)
    for row in result:
        branches = ("platform_stop", "supported_landing_stop")
        summary = {key: value for key, value in row.items() if key not in {"samples", *branches}}
        for branch in branches:
            if branch in row:
                summary[branch] = {key: value for key, value in row[branch].items()
                                   if key not in {"samples", "hold_trace"}}
        print(json.dumps(summary))


if __name__ == "__main__":
    main()
