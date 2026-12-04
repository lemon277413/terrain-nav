"""Find static stair support configurations within the stock robot's limits."""

import json
import sys
from pathlib import Path

import mujoco
import numpy as np
from scipy.optimize import least_squares, linprog

from terrain_nav.adapters.sim_mujoco.controller import DEFAULT_ANGLES, TAU_LIMIT
from terrain_nav.tools.day_stair_staged_support import foot_ids, setup


def jacobians(model, data, geoms):
    jac = np.empty((len(geoms), 3, model.nv))
    for k, geom in enumerate(geoms):
        mujoco.mj_jacGeom(model, data, jac[k], None, geom)
    return jac


def configure(model, data, feet, base, pitch, desired, *, orientation=None, reference_yaw=None):
    data.qpos[:3] = base
    if orientation is None:
        cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
        if reference_yaw is None:
            orientation = [cp, 0., sp, 0.]
        else:
            cy, sy = np.cos(reference_yaw / 2), np.sin(reference_yaw / 2)
            orientation = [cy * cp, -sy * sp, cy * sp, sy * cp]
    data.qpos[3:7] = orientation
    lo, hi = model.jnt_range[1:].T

    def update(q):
        data.qpos[7:] = q
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)

    def residual(q):
        update(q)
        return (data.geom_xpos[feet] - desired).ravel()

    def jac(q):
        update(q)
        return jacobians(model, data, feet)[:, :, 6:].reshape(-1, len(lo))

    result = least_squares(residual, DEFAULT_ANGLES, jac=jac, bounds=(lo, hi), max_nfev=45)
    error = float(np.max(np.linalg.norm(residual(result.x).reshape(-1, 3), axis=1)))
    if error > 0.0015:
        return "ik", None
    min_joint_margin = float(min(np.min(result.x - lo), np.min(hi - result.x)))
    if min_joint_margin < np.deg2rad(2.):
        return "joint_margin", None
    mujoco.mj_forward(model, data)
    return None, {"joint_angles_rad": result.x.tolist(), "max_foot_error_m": error,
                  "minimum_joint_margin_deg": float(np.rad2deg(min_joint_margin))}


def static_load(model, data, feet, supporting, allowed_surfaces, balanced=False):
    for i, contact in enumerate(data.contact[:data.ncon]):
        if contact.dist >= -0.003:
            continue
        return "penetration", None
    actual_surfaces = {index: set() for index in supporting}
    for contact in data.contact[:data.ncon]:
        a, b = (int(g) for g in contact.geom)
        for k in supporting:
            if feet[k] in (a, b) and abs(contact.frame[2]) > 0.85:
                actual_surfaces[k].add(b if a == feet[k] else a)
    if any(surfaces != {allowed_surfaces[k]} for k, surfaces in actual_surfaces.items()):
        return "wrong_support_contact", None
    # Solve for upward forces on horizontal planes, with positive support
    # loads and static actuator torques inside the simulation limits.
    feet_support = [feet[k] for k in supporting]
    xy = data.geom_xpos[feet_support, :2]
    com = data.subtree_com[0, :2]
    weight = float(np.sum(model.body_mass) * -model.opt.gravity[2])
    moment = np.vstack([np.ones(len(feet_support)), xy.T])
    force_jac = jacobians(model, data, feet_support)[:, 2, 6:].T
    grav_torque = data.qfrc_bias[6:].copy()
    bounds = [(0.05 * weight, None)] * len(feet_support)
    inequality = np.vstack([force_jac, -force_jac])
    limits = np.r_[TAU_LIMIT + grav_torque, TAU_LIMIT - grav_torque]
    objective = np.zeros(len(feet_support))
    if balanced and len(feet_support) == 4:
        # Maximize the least loaded foot with the same static equations.
        moment = np.pad(moment, ((0, 0), (0, 1)))
        inequality = np.vstack([np.pad(inequality, ((0, 0), (0, 1))),
                                np.c_[-np.eye(4), np.ones(4)]])
        limits = np.r_[limits, np.zeros(4)]
        objective = np.r_[objective, -1.]
        bounds.append((0., None))
    loads = linprog(objective, A_eq=moment, b_eq=weight * np.r_[1., com],
                    A_ub=inequality, b_ub=limits, bounds=bounds, method="highs")
    if not loads.success:
        return "static_balance", None
    normal_forces = loads.x[:len(feet_support)]
    max_fraction = float(np.max(np.abs(grav_torque - force_jac @ normal_forces) / TAU_LIMIT))
    return None, {"com_xy_m": com.tolist(), "foot_load_n": normal_forces.tolist(),
                  "max_static_torque_fraction_of_limit": max_fraction}


def stance(rise, kind):
    model, data, params = setup(rise, False, 1.2)
    names = foot_ids(model)
    feet = sorted(names)
    assert [names[g].split("_")[1:3] for g in feet] == [
        ["front", "left"], ["front", "right"], ["rear", "left"], ["rear", "right"],
    ]
    ground = next(i for i in range(model.ngeom) if model.geom_type[i] == mujoco.mjtGeom.mjGEOM_PLANE)
    first, second = [model.geom(f"measured_tread_{i}").id for i in range(2)]
    base_x = params.start_x
    if kind == "both_front_on_first":
        xs = [0.16, 0.16, -0.29, -0.29]
        heights, surfaces = [rise, rise, 0., 0.], [first, first, ground, ground]
        supporting = (0, 1, 2, 3)
        x_offsets = (-.14, -.10, -.06, -.02)
    else:
        xs = [0.48, 0.48, 0.10, -0.20] if kind == "first_rear_swing" else [0.48, 0.48, 0.12, 0.12]
        heights = [2 * rise, 2 * rise, rise + .025, 0.] if kind == "first_rear_swing" else [2 * rise, 2 * rise, rise, rise]
        surfaces = [second, second, first, ground if kind == "first_rear_swing" else first]
        supporting = (0, 1, 3) if kind == "first_rear_swing" else (0, 1, 2, 3)
        x_offsets = (.12, .16, .20, .24, .28)
    z = np.asarray(heights) + model.geom_size[feet, 0] - 0.001
    target = np.c_[base_x + np.asarray(xs), [.16, -.16, .16, -.16], z]
    failed = {}
    solutions = []
    for xx in x_offsets:
        for yy in (0., -.06, .06):
            for zz in (0.34, 0.39, 0.44, 0.49, 0.54, 0.59, 0.64):
                for pitch in (0., -10., -20.):
                    base = np.array([base_x + xx, yy, zz])
                    reason, ik = configure(model, data, feet, base, np.deg2rad(pitch), target)
                    if reason is None:
                        reason, support = static_load(model, data, feet, supporting, surfaces)
                    if reason is None:
                        solutions.append({"base_xyz_m": base.tolist(), "pitch_deg": pitch, **ik, **support})
                    else:
                        failed[reason] = failed.get(reason, 0) + 1
    best = min(solutions, key=lambda r: r["max_static_torque_fraction_of_limit"], default=None)
    return {"rise_m": rise, "stance": kind, "target_foot_centers_m": target.tolist(),
            "supporting_feet": [names[feet[k]] for k in supporting], "solution_count": len(solutions),
            "failures": failed, "example": best}


if __name__ == "__main__":
    results = [stance(rise, name) for rise in (0.05, 0.15)
               for name in ("both_front_on_first", "first_rear_swing", "both_rear_on_first")]
    with Path(sys.argv[1]).open("x", encoding="utf-8") as stream:
        json.dump(results, stream, allow_nan=False)
