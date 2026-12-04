"""Test the next riser from a verified stance on an extended first tread."""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from terrain_nav.adapters.sim_mujoco import scenarios
from terrain_nav.adapters.sim_mujoco.controller import CONTROL_DECIMATION, PolicyController, reset_for_policy
from terrain_nav.sim.run_sim import robot_pose


def setup(rise, staged, staged_x):
    params = scenarios.SceneParams(stair_rise=rise)
    spec = scenarios.build_spec("stairs", params)
    steps = spec.worldbody.geoms[-(params.stair_count + 1):-1]
    for i, geom in enumerate(steps):
        geom.name = f"measured_tread_{i}"
    if staged:
        # Only extend the first surface backward. The second riser stays at x=1.80.
        first = steps[0]
        first.pos = [1.30, 0.0, rise / 2]
        first.size = [0.50, params.stair_width / 2, rise / 2]
    model = spec.compile()
    model.opt.timestep = 0.005
    data = mujoco.MjData(model)
    reset_for_policy(model, data, xy=(staged_x if staged else 1.20, 0.0))
    if staged:
        data.qpos[2] += rise + 0.04
        mujoco.mj_forward(model, data)
    return model, data, params


def foot_ids(model):
    return {i: model.body(int(b)).name for i, b in enumerate(model.geom_bodyid)
            if model.geom_type[i] == mujoco.mjtGeom.mjGEOM_SPHERE
            and model.body(int(b)).name.endswith("_calf")}


def loaded_top(model, data, feet, geom_id):
    geom = model.geom(geom_id)
    low = geom.pos[0] - geom.size[0]
    high = geom.pos[0] + geom.size[0]
    top = geom.pos[2] + geom.size[2]
    loads = set()
    force = np.empty(6)
    for index, c in enumerate(data.contact[:data.ncon]):
        a, b = c.geom
        foot = b if a == geom_id else a if b == geom_id else -1
        x, _, z = c.pos
        if foot not in feet or abs(c.frame[2]) < 0.85 or not low < x < high or abs(z - top) > 0.015:
            continue
        mujoco.mj_contactForce(model, data, index, force)
        if force[0] > 1.0:
            loads.add(feet[foot])
    return loads


def record_swing(stats, model, data, feet, target, elapsed):
    toe = float(target.pos[0] - target.size[0])
    top = float(target.pos[2] + target.size[2])
    half_width = float(target.size[1])
    for geom_id, name in feet.items():
        radius = float(model.geom_size[geom_id, 0])
        x, y, z = (float(v) for v in data.geom_xpos[geom_id])
        if abs(y) + radius > half_width:
            continue
        stat = stats[name]
        stat["max_x_m"] = max(stat["max_x_m"], x) if stat["max_x_m"] is not None else x
        clearance = z - radius - top
        if x < toe:
            prior = stat["max_approach_clearance_m"]
            if prior is None or clearance > prior:
                stat["max_approach_clearance_m"] = clearance
        if toe - radius <= x <= toe + radius:
            prior = stat["max_edge_clearance_m"]
            if prior is None or clearance > prior:
                stat["max_edge_clearance_m"] = clearance
                stat["max_edge_clearance_at_s"] = elapsed
        if x - radius >= toe and clearance >= 0 and stat["first_over_edge_s"] is None:
            stat["first_over_edge_s"] = elapsed


def run_case(rise, staged, staged_x=1.50):
    model, data, params = setup(rise, staged, staged_x)
    feet = foot_ids(model)
    if len(feet) != 4:
        raise RuntimeError("Expected four foot collision spheres")
    ctrl = PolicyController(model, data)
    if staged:
        first = model.geom("measured_tread_0").id
        for _ in range(50):
            ctrl.step()
        support = loaded_top(model, data, feet, first)
        if len(support) != 4 or np.linalg.norm(data.qvel[:2]) > 0.10:
            return {"rise": rise, "staged": staged, "valid_start": False, "start_support": sorted(support),
                    "start_xyz": data.qpos[:3].tolist()}
    else:
        support = set()
    target = model.geom(f"measured_tread_{int(staged)}")
    tread_end = target.pos[0] + target.size[0]
    start = data.qpos[:3].tolist()
    time0 = float(data.time)
    events = {}
    swing = {name: {"max_x_m": None, "max_approach_clearance_m": None, "max_edge_clearance_m": None,
                    "max_edge_clearance_at_s": None, "first_over_edge_s": None}
             for name in feet.values()}
    trace = []
    for _ in range(500):
        yaw = robot_pose(data)[2]
        ctrl.set_command(0.8, 0.0, float(np.clip(-2.0 * yaw, -0.9, 0.9)))
        action = ctrl.policy_action()
        for _ in range(CONTROL_DECIMATION):
            data.ctrl[:] = ctrl.pd_torque(action)
            mujoco.mj_step(model, data)
            elapsed = float(data.time) - time0
            x, y, z = data.qpos[:3]
            loads = loaded_top(model, data, feet, target.id)
            for foot in sorted(loads):
                events.setdefault(foot, elapsed)
            if x > tread_end:
                events.setdefault("crossed", elapsed)
            if abs(y) > params.stair_width / 2 or z < target.pos[2] + target.size[2] - rise + 0.20:
                events.setdefault("exit_or_fall", elapsed)
            if "exit_or_fall" not in events:
                record_swing(swing, model, data, feet, target, elapsed)
            trace.append([elapsed, float(x), float(y), float(z), sorted(loads)])
    crossed = events.get("crossed", float("inf"))
    first_unsafe = events.get("exit_or_fall", float("inf"))
    front_and_rear = all(any(events.get(f, float("inf")) < crossed for f in feet.values() if end in f)
                         for end in ("front", "rear"))
    return {"rise": rise, "staged": staged, "valid_start": True, "start_support": sorted(support),
            "start_xyz": start, "clean_transition": crossed < first_unsafe and front_and_rear,
            "events": events, "swing_before_exit_or_fall": swing,
            "sample_fields": ["time_s", "x", "y", "z", "loaded_target_feet"],
            "trace": trace}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--staged-x", nargs="+", type=float, default=[1.50],
                        help="initial base x values on the diagnostic landing")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("use a new output file")
    if any(not 1.15 <= x <= 1.50 for x in args.staged_x):
        parser.error("staged x must be between 1.15 and 1.50 m")
    results = []
    for rise in (0.05, 0.15):
        results.append(run_case(rise, False))
        results.extend(run_case(rise, True, x) for x in args.staged_x)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(results, stream, allow_nan=False)
    for row in results:
        print(json.dumps({key: value for key, value in row.items() if key != "trace"}))


if __name__ == "__main__":
    main()
