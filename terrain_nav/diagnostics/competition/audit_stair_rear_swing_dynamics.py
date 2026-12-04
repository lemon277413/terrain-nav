"""Execute the isolated 15 cm rear-foot reference in MuJoCo under gravity."""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from terrain_nav.adapters.sim_mujoco.controller import KD, KP, TAU_LIMIT, quat_to_matrix
from terrain_nav.diagnostics.competition.audit_stair_static_stances import jacobians
from terrain_nav.tools.day_stair_staged_support import foot_ids, loaded_top, setup


def dyn_references(model, base, pitch, poses, feet):
    data = mujoco.MjData(model)
    data.qpos[:3] = base
    data.qpos[3:7] = [np.cos(pitch / 2), 0., np.sin(pitch / 2), 0.]
    qpos = np.array([pose["joint_angles_rad"] for pose in poses])
    feedforward = []
    for q, point in zip(qpos, poses):
        data.qpos[7:] = q
        mujoco.mj_forward(model, data)
        jac = jacobians(model, data, [feet[i] for i in (0, 1, 3)])[:, 2, 6:]
        feedforward.append(data.qfrc_bias[6:] - jac.T @ point["foot_load_n"])
    return qpos, np.array(feedforward)


def floor_load(model, data, ground, foot):
    force = np.zeros(6)
    for index, c in enumerate(data.contact[:data.ncon]):
        if {ground, foot} == set(c.geom) and abs(c.frame[2]) > 0.85:
            mujoco.mj_contactForce(model, data, index, force)
            if force[0] > 1.0:
                return True
    return False


def run(path, duration, move_rear_foot=True, horizontal_feedback=False):
    model, data, _ = setup(0.15, False, 1.2)
    feet_by_geom = foot_ids(model)
    feet = sorted(feet_by_geom)
    ground = next(i for i in range(model.ngeom) if model.geom_type[i] == mujoco.mjtGeom.mjGEOM_PLANE)
    first = model.geom("measured_tread_0").id
    second = model.geom("measured_tread_1").id
    base = np.array(path["fixed_base_xyz_m"])
    pitch = np.deg2rad(path["pitch_deg"])
    poses = path["pose_checks"]
    q_des, ff_torque = dyn_references(model, base, pitch, poses, feet)
    data.qpos[:3] = base
    data.qpos[3:7] = [np.cos(pitch / 2), 0., np.sin(pitch / 2), 0.]
    data.qpos[7:] = q_des[0]
    data.qvel[:] = 0.
    mujoco.mj_forward(model, data)
    dt = float(model.opt.timestep)
    assert model.nu == len(TAU_LIMIT) and np.allclose(model.actuator_gear[:, 0], 1.)
    stages = (0.4, duration, 0.5)
    mass = float(np.sum(model.body_mass))
    support_feet = [feet[i] for i in (0, 1, 3)]
    nominal_loads = np.array([pose["foot_load_n"] for pose in poses])
    rows = []
    abort = None
    for step in range(round(sum(stages) / dt)):
        elapsed = step * dt
        progress = float(np.clip((elapsed - stages[0]) / duration, 0., 1.)) if move_rear_foot else 0.
        loc = progress * (len(poses) - 1)
        left = int(loc)
        right = min(left + 1, len(poses) - 1)
        fraction = loc - left
        desired = (1. - fraction) * q_des[left] + fraction * q_des[right]
        nominal_ff = (1. - fraction) * ff_torque[left] + fraction * ff_torque[right]
        torque = nominal_ff + KP * (desired - data.qpos[7:]) - KD * data.qvel[6:]
        if horizontal_feedback:
            # Fixed-gain body-position feedback in this isolated experiment.
            # Distribute the horizontal reaction by the reference vertical loads.
            frequency = 6.0
            force = -mass * (frequency**2 * (data.qpos[:2] - base[:2])
                             + 2. * frequency * data.qvel[:2])
            max_horizontal = 0.35 * mass * -model.opt.gravity[2]
            norm = np.linalg.norm(force)
            if norm > max_horizontal:
                force *= max_horizontal / norm
            weights = (1. - fraction) * nominal_loads[left] + fraction * nominal_loads[right]
            weights /= np.sum(weights)
            jac = jacobians(model, data, support_feet)[:, :2, 6:]
            torque -= np.einsum("fij,fi->j", jac, weights[:, None] * force)
        data.ctrl[:] = np.clip(torque, -TAU_LIMIT, TAU_LIMIT)
        mujoco.mj_step(model, data)
        # Update pose-dependent positions and contacts at the integrated state.
        mujoco.mj_forward(model, data)
        upright = quat_to_matrix(data.qpos[3:7])[2, 2]
        tilt = float(np.rad2deg(np.arccos(np.clip(upright, -1., 1.))))
        drift = float(np.linalg.norm(data.qpos[:3] - base))
        on_second = loaded_top(model, data, feet_by_geom, second)
        on_first = loaded_top(model, data, feet_by_geom, first)
        trailing_on_ground = floor_load(model, data, ground, feet[3])
        three = feet_by_geom[feet[0]] in on_second and feet_by_geom[feet[1]] in on_second and trailing_on_ground
        swing_pos = data.geom_xpos[feet[2]].tolist()
        rows.append({"elapsed_s": float(data.time), "tilt_deg": tilt, "drift_m": drift,
                     "body_speed_mps": float(np.linalg.norm(data.qvel[:3])),
                     "peak_torque_fraction": float(np.max(np.abs(data.ctrl) / TAU_LIMIT)),
                     "three_support_contacts": three, "swing_loaded_first": feet_by_geom[feet[2]] in on_first,
                     "swing_xyz_m": swing_pos})
        if tilt > 35. or drift > 0.15:
            abort = {"time_s": float(data.time), "tilt_deg": tilt, "drift_m": drift}
            break
    hold = rows[-round(0.25 / dt):]
    settle = (abort is None and all(point["swing_loaded_first"] and point["three_support_contacts"]
                                    and point["body_speed_mps"] < 0.05 for point in hold))
    return {"swing_duration_s": duration, "moves_rear_foot": move_rear_foot,
            "horizontal_feedback": horizontal_feedback, "abort": abort, "steady_landing": settle,
            "first_actual_loaded_time_s": next((r["elapsed_s"] for r in rows if r["swing_loaded_first"]), None),
            "rows": rows}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--horizontal-feedback", action="store_true")
    args = parser.parse_args()
    data = json.loads(args.reference.read_bytes())
    path = next(p for p in data if p["tested_lift_over_tread_m"] == 0.025)
    assert path["first_failure"] is None
    results = [run(path, duration, move_rear_foot=move, horizontal_feedback=args.horizontal_feedback)
               for duration, move in ((0.6, True), (1.2, True), (1.2, False))]
    with args.output.open("x", encoding="utf-8") as out:
        json.dump(results, out, allow_nan=False)
