"""Contact-wrench allocation for an isolated MuJoCo stair experiment."""

import numpy as np
from scipy.optimize import Bounds, LinearConstraint, minimize

from terrain_nav.adapters.sim_mujoco.controller import TAU_LIMIT, quat_to_matrix


def torque_for_support(model, data, foot_xyz, jac, desired_base, desired_xy_velocity, pitch,
                       nominal_normal, other_torque, previous=None, surface_normals=None, *, roll_ref=0., yaw_ref=None,
                       xy_gain=36., normal_feedback=None):
    n = len(foot_xyz)
    mass = float(np.sum(model.body_mass))
    weight = mass * -model.opt.gravity[2]
    xy_force = mass * (xy_gain * (desired_base[:2] - data.qpos[:2])
                       + 12. * (desired_xy_velocity - data.qvel[:2]))
    z_force = weight + mass * (36. * (desired_base[2] - data.qpos[2]) - 12. * data.qvel[2])
    rotation = quat_to_matrix(data.qpos[3:7])
    roll = np.arctan2(rotation[2, 1], rotation[2, 2])
    actual_pitch = np.arcsin(np.clip(-rotation[2, 0], -1., 1.))
    yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
    yaw_error = yaw if yaw_ref is None else np.arctan2(np.sin(yaw - yaw_ref), np.cos(yaw - yaw_ref))
    omega = rotation @ data.qvel[3:6]
    angular = -np.array([24., 24., 18.]) * [roll - roll_ref, actual_pitch - pitch, yaw_error] - [4.5, 4.5, 3.5] * omega
    desired_wrench = np.r_[xy_force, z_force, angular]

    com = data.subtree_com[0]
    arms = foot_xyz - com
    wrench = np.zeros((6, n * 3))
    friction = np.zeros((4 * n, n * 3))
    normal_rows = np.zeros((n, n * 3))
    gravity = data.qfrc_bias[6:].copy()
    for i, arm in enumerate(arms):
        interval = slice(3 * i, 3 * i + 3)
        wrench[:3, interval] = np.eye(3)
        wrench[3:, interval] = np.cross(arm, np.eye(3)).T
        normal = np.array([0., 0., 1.]) if surface_normals is None else surface_normals[i]
        tangent = np.cross([0., 1., 0.], normal)
        tangent /= np.linalg.norm(tangent)
        across = np.cross(normal, tangent)
        friction[4 * i:4 * i + 4, interval] = [tangent - .40 * normal, -tangent - .40 * normal,
                                              across - .40 * normal, -across - .40 * normal]
        normal_rows[i, interval] = normal

    reference = np.zeros((n, 3))
    reference[:, 2] = nominal_normal
    reference = reference.ravel()
    limits_rhs = gravity + other_torque
    torques = jac.reshape(-1, len(TAU_LIMIT)).T
    rows = [friction, torques]
    lower = np.r_[np.full(4 * n, -np.inf), limits_rhs - TAU_LIMIT]
    upper = np.r_[np.zeros(4 * n), limits_rhs + TAU_LIMIT]
    if surface_normals is None:
        bounds = Bounds(np.tile([-np.inf, -np.inf, 3.], n), np.tile([np.inf, np.inf, .85 * weight], n))
    else:
        rows.append(normal_rows)
        lower = np.r_[lower, np.full(n, 3.)]
        upper = np.r_[upper, np.full(n, .85 * weight)]
        bounds = Bounds(np.full(n * 3, -np.inf), np.full(n * 3, np.inf))
    constraint = LinearConstraint(np.vstack(rows), lower, upper)
    metric = np.array([1., 1., 1., 4., 4., 4.])
    design = wrench * metric[:, None]
    desired = desired_wrench * metric
    if normal_feedback is not None:
        rear, target, gain = normal_feedback
        scale = np.sqrt(gain)
        design = np.vstack((design, scale * normal_rows[rear]))
        desired = np.r_[desired, scale * target]

    def objective(f):
        error = design @ f - desired
        return .5 * (error @ error + .002 * np.linalg.norm(f - reference)**2)

    def gradient(f):
        return design.T @ (design @ f - desired) + .002 * (f - reference)

    solution = minimize(objective, reference if previous is None else previous, jac=gradient,
                        bounds=bounds, constraints=(constraint,), method="SLSQP",
                        options={"ftol": 1e-8, "maxiter": 80})
    if not solution.success:
        return None, None, {"solver_status": int(solution.status)}
    force = solution.x
    commanded_torque = limits_rhs - torques @ force
    error = wrench @ force - desired_wrench
    return commanded_torque, force, {"solver_status": 0, "forces_n": force.reshape(n, 3).tolist(),
                                     "wrench_error": error.tolist()}
