"""Check continuous front-foot entry from flat ground onto the stock 15 cm tread."""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from terrain_nav.adapters.sim_mujoco.controller import KD, KP, TAU_LIMIT, quat_to_matrix
from terrain_nav.diagnostics.competition.audit_stair_rear_swing_dynamics import floor_load
from terrain_nav.diagnostics.competition.audit_stair_static_stances import configure, jacobians, static_load
from terrain_nav.diagnostics.competition.stair_support_allocator import torque_for_support
from terrain_nav.tools.day_stair_staged_support import foot_ids, loaded_top, setup


def curve(values, u):
    f = u * u * (3. - 2. * u)
    return (1. - f) * values[0] + f * values[1]


def reference(model, data, feet, ground, tread, final_hold_s=.75, rear_steps=False,
              rear_lateral_offset=0., rear_approach_only=False, right_front_landing_x=1.63,
              left_rear_approach_x=1.23):
    pitch = np.deg2rad(-10.)
    base = np.array([1.19, 0., .34])
    feet_xyz = np.c_[[1.38, 1.38, .98, .98], [.16, -.16, .16, -.16],
                     model.geom_size[feet, 0] - .001]
    support_surface = [ground] * 4
    timeline = [("start_hold", base, None, .40),
                ("shift_right", np.array([1.17, -.065, .34]), None, .80),
                ("front_left_swing", None, 0, 1.40),
                ("left_tread_hold", None, None, .35),
                ("shift_left", np.array([1.23, .065, .36]), None, 1.0),
                ("front_right_swing", None, 1, 1.40),
                ("two_front_feet_hold", None, None, final_hold_s)]
    if rear_approach_only:
        timeline.extend([
            ("shift_to_rear_right_support", np.array([1.29, -.055, .36]), None, 1.0),
            ("rear_left_approach_swing", None, 2, 1.4),
            ("rear_left_approach_hold", None, None, .5),
            ("shift_to_rear_left_support", np.array([1.37, .10, .37]), None, 1.0),
            ("rear_right_approach_swing", None, 3, 1.4),
            ("rear_approach_hold", np.array([1.35, 0., .37]), None, 2.0),
        ])
    elif rear_steps:
        timeline.extend([
            ("shift_to_rear_right_support", np.array([1.33, -.055, .37]), None, 1.0),
            ("rear_left_swing", None, 2, 1.6),
            ("rear_left_tread_hold", None, None, .5),
            ("shift_to_rear_left_support", np.array([1.43, .055, .37]), None, 1.0),
            ("rear_right_swing", None, 3, 1.6),
            ("center_on_first_tread", np.array([1.57, 0., .41]), None, 1.0),
            ("all_feet_first_hold", None, None, 1.5),
        ])
    return build_reference(model, data, feet, tread, pitch, base, feet_xyz,
                           support_surface, timeline, rear_lateral_offset, right_front_landing_x,
                           left_rear_approach_x=left_rear_approach_x)


def build_reference(model, data, feet, tread, pitch, base, feet_xyz, support_surface,
                    timeline, rear_lateral_offset=0., right_front_landing_x=1.63,
                    balanced_load=False, left_rear_approach_x=1.23, landing_by_phase=None,
                    pitch_by_phase=None, clear_takeoff=False, landing_hover_x_offset=0., reference_yaw=None,
                    swing_lift=.035):
    points = []
    failure = None
    dt = .02
    initial_pitch = pitch
    for phase, destination_base, swing, seconds in timeline:
        start_pitch = pitch
        end_pitch = pitch if pitch_by_phase is None else pitch_by_phase.get(phase, pitch)
        start_base = base.copy()
        end_base = start_base if destination_base is None else destination_base
        start = feet_xyz.copy()
        finish = start.copy()
        place_on_ground = "approach_swing" in phase
        reseat_on_tread = phase == "front_right_reseat"
        if swing is not None:
            finish[swing, 0] = 1.23 if place_on_ground else (1.63 if swing < 2 else 1.53)
            if swing == 1:
                finish[swing, 0] = right_front_landing_x
            if swing == 2 and place_on_ground:
                finish[swing, 0] = left_rear_approach_x
            if not place_on_ground and not reseat_on_tread:
                finish[swing, 2] += .15
            if swing >= 2 and not place_on_ground:
                finish[swing, 1] += np.sign(finish[swing, 1]) * rear_lateral_offset
            if landing_by_phase is not None and phase in landing_by_phase:
                finish[swing] = landing_by_phase[phase][0]
        support = [i for i in range(4) if i != swing]
        for i in range(round(seconds / dt) + 1):
            u = i / round(seconds / dt)
            base = curve((start_base, end_base), u)
            feet_xyz = start.copy()
            if swing is not None:
                lift_start = start[swing].copy()
                lift_end = finish[swing].copy()
                lift_end[0] += landing_hover_x_offset
                reference_z = max(start[swing, 2], finish[swing, 2]) if clear_takeoff else finish[swing, 2]
                lift_start[2] = lift_end[2] = reference_z + swing_lift
                if u <= .35:
                    feet_xyz[swing] = curve((start[swing], lift_start), u / .35)
                elif u <= .70:
                    feet_xyz[swing] = curve((lift_start, lift_end), (u - .35) / .35)
                else:
                    feet_xyz[swing] = curve((lift_end, finish[swing]), (u - .70) / .30)
            if end_pitch != start_pitch:
                pitch = float(curve((start_pitch, end_pitch), u))
            reason, fit = configure(model, data, feet, base, pitch, feet_xyz, reference_yaw=reference_yaw)
            if reason is None:
                reason, loads = static_load(model, data, feet, support, support_surface, balanced_load)
            if reason is not None:
                failure = {"phase": phase, "index": i, "reason": reason,
                           "base_xyz_m": base.tolist(), "feet_xyz_m": feet_xyz.tolist()}
                return initial_pitch, points, failure
            load_weights = np.zeros(4)
            load_weights[support] = loads["foot_load_n"]
            jac = jacobians(model, data, feet)[:, 2, 6:]
            ff = data.qfrc_bias[6:] - jac.T @ load_weights
            points.append({"phase": phase, "base": base.tolist(), "target_feet": feet_xyz.tolist(),
                           "q": fit["joint_angles_rad"], "ff": ff.tolist(),
                           "loads": load_weights.tolist(), "swing": swing,
                           "support_surfaces": support_surface.copy(), "pitch_rad": pitch})
        if swing is not None and not place_on_ground:
            support_surface[swing] = (landing_by_phase[phase][1]
                                       if landing_by_phase is not None and phase in landing_by_phase else tread)
    return initial_pitch, points, failure


def execute(model, data, feet, ground, tread, pitch, reference_points, attitude_feedback=False,
            right_foot_feedback=False, hold_yaw_feedback=False, initial_y_offset=0.,
            yaw_feedback_all_phases=False, initialize=True, stance_xy_feedback=False, handoff_blend_s=0.,
            stance_z_feedback=False, require_rear_swing_ready=False, allocate_swing_support=False,
            allocate_hold_support=False, observe_frame=None, full_contact_allocator=False, landing_probe=False,
            landing_probe_foot=0, probe_travel_m=0., reference_yaw=None, target_yaw=0.,
            max_drift=.15):
    dt = float(model.opt.timestep)
    qpos = np.asarray([r["q"] for r in reference_points])
    base = np.asarray([r["base"] for r in reference_points])
    feedforward = np.asarray([r["ff"] for r in reference_points])
    loads = np.asarray([r["loads"] for r in reference_points])
    foot_refs = np.asarray([r["target_feet"] for r in reference_points])
    if initialize:
        data.qpos[:3] = base[0]
        data.qpos[1] += initial_y_offset
        cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
        if reference_yaw is None:
            data.qpos[3:7] = [cp, 0., sp, 0.]
        else:
            cy, sy = np.cos(reference_yaw / 2), np.sin(reference_yaw / 2)
            data.qpos[3:7] = [cy * cp, -sy * sp, cy * sp, sy * cp]
        data.qpos[7:] = qpos[0]
        data.qvel[:] = 0.
        mujoco.mj_forward(model, data)
    mass = float(np.sum(model.body_mass))
    names = foot_ids(model)
    rows = []
    abort = None
    previous_command = data.ctrl.copy()
    checked_phases = set()
    allocator_state = None
    last_support_count = 0
    last_contact_set = ()
    grounded_rear_right_ticks = 0
    probe_depth = 0.
    probe_touchdown = False
    probe_started = False
    for i in range(round((len(qpos) - 1) * .02 / dt)):
        location = i * dt / .02
        left, right = int(location), min(int(location) + 1, len(qpos) - 1)
        u = location - left
        phase = reference_points[left]["phase"]
        probe_force_z = 0.
        pitch_a = reference_points[left].get("pitch_rad", pitch)
        pitch_b = reference_points[right].get("pitch_rad", pitch)
        target_pitch = pitch_a if pitch_a == pitch_b else (1. - u) * pitch_a + u * pitch_b
        if (require_rear_swing_ready and phase in ("rear_right_unload", "rear_right_approach_swing")
                and phase not in checked_phases):
            recent = rows[-round(.25 / dt):]
            unloaded = phase == "rear_right_approach_swing" and "rear_right_unload" in checked_phases
            if unloaded:
                supported = all(row["vertical_contacts_n"]["link_rear_left_calf"] > 1.
                                and row["vertical_contacts_n"]["link_rear_right_calf"] < 10. for row in recent)
            else:
                supported = all(row["rear_grounded"] for row in recent)
            ready = (supported and len(recent) == round(.25 / dt)
                     and all(len(row["tread_feet"]) == 2 and row["body_speed_mps"] < .05 for row in recent))
            if not ready:
                abort = {**rows[-1], "reason": "rear_swing_support_not_stable"}
                break
            checked_phases.add(phase)
        target = (1. - u) * qpos[left] + u * qpos[right]
        desired_xy = (1. - u) * base[left, :2] + u * base[right, :2]
        desired_vel = (base[right, :2] - base[left, :2]) / .02
        torque = (1. - u) * feedforward[left] + u * feedforward[right]
        torque += KP * (target - data.qpos[7:]) - KD * data.qvel[6:]
        force = -mass * (36. * (data.qpos[:2] - desired_xy) + 12. * (data.qvel[:2] - desired_vel))
        max_force = .35 * mass * -model.opt.gravity[2]
        if np.linalg.norm(force) > max_force:
            force *= max_force / np.linalg.norm(force)
        vertical_load = (1. - u) * loads[left] + u * loads[right]
        weights = vertical_load / vertical_load.sum()
        full_jac = jacobians(model, data, feet)
        jac = full_jac[:, :, 6:]
        torque -= np.einsum("fij,fi->j", jac[:, :2], weights[:, None] * force)
        if attitude_feedback:
            rotation = quat_to_matrix(data.qpos[3:7])
            roll = np.arctan2(rotation[2, 1], rotation[2, 2])
            actual_pitch = np.arcsin(np.clip(-rotation[2, 0], -1., 1.))
            angular = rotation @ data.qvel[3:6]
            moment = -24. * np.array([roll, actual_pitch - target_pitch]) - 4.5 * angular[:2]
            support = vertical_load > 1.
            xy = data.geom_xpos[feet, :2][support] - data.subtree_com[0, :2]
            matrix = np.vstack([np.ones(len(xy)), xy[:, 1], -xy[:, 0]])
            adjustment = np.linalg.lstsq(matrix, np.r_[0., moment], rcond=None)[0]
            negative = adjustment < 0.
            scale = 1.
            if np.any(negative):
                scale = min(1., float(np.min((vertical_load[support][negative] - 1.) / -adjustment[negative])))
            torque -= jac[support, 2].T @ (scale * adjustment)
        foot_force = np.zeros(3)
        swing = reference_points[left]["swing"]
        if (full_contact_allocator and swing is not None) or (right_foot_feedback and swing == 1) or swing in (2, 3):
            target_pos = (1. - u) * foot_refs[left, swing] + u * foot_refs[right, swing]
            target_velocity = (foot_refs[right, swing] - foot_refs[left, swing]) / .02
            foot_velocity = full_jac[swing] @ data.qvel
            foot_force = (220. * (target_pos - data.geom_xpos[feet[swing]])
                          + 12. * (target_velocity - foot_velocity))
            max_swing_force = .25 * mass * -model.opt.gravity[2]
            if np.linalg.norm(foot_force) > max_swing_force:
                foot_force *= max_swing_force / np.linalg.norm(foot_force)
            torque += jac[swing].T @ foot_force
        if yaw_feedback_all_phases or (hold_yaw_feedback and phase == "two_front_feet_hold"):
            rotation = quat_to_matrix(data.qpos[3:7])
            yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
            angular = rotation @ data.qvel[3:6]
            yaw_moment = -18. * (yaw - target_yaw) - 3.5 * angular[2]
            yaw_support = vertical_load > 1.
            xy = data.geom_xpos[feet, :2][yaw_support]
            arms = xy - xy.mean(axis=0)
            tangent = np.c_[-arms[:, 1], arms[:, 0]]
            yaw_forces = tangent * (yaw_moment / np.sum(arms**2))
            force_limits = .25 * vertical_load[yaw_support]
            force_norms = np.linalg.norm(yaw_forces, axis=1)
            nonzero = force_norms > 1e-6
            if np.any(nonzero):
                yaw_forces *= min(1., float(np.min(force_limits[nonzero] / force_norms[nonzero])))
            torque -= np.einsum("fij,fi->j", jac[yaw_support, :2], yaw_forces)
        if stance_xy_feedback:
            expected_feet = (1. - u) * foot_refs[left] + u * foot_refs[right]
            loaded = loaded_top(model, data, names, tread)
            contact = np.array([names[g] in loaded if point[2] > .1 else floor_load(model, data, ground, g)
                                for g, point in zip(feet, expected_feet)])
            active = (vertical_load > 1.) & contact
            xy_error = expected_feet[active, :2] - data.geom_xpos[feet, :2][active]
            force = 300. * xy_error - 18. * (full_jac[active, :2] @ data.qvel)
            cap = .20 * vertical_load[active]
            norm = np.linalg.norm(force, axis=1)
            force *= np.minimum(1., cap / np.maximum(norm, 1e-6))[:, None]
            torque += np.einsum("fij,fi->j", jac[active, :2], force)
        support_z_force = np.zeros(4)
        if stance_z_feedback:
            active = vertical_load > 1.
            target_z = (1. - u) * foot_refs[left, active, 2] + u * foot_refs[right, active, 2]
            height_error = target_z - data.geom_xpos[feet, 2][active]
            vertical_speed = full_jac[active, 2] @ data.qvel
            limit = .30 * mass * -model.opt.gravity[2]
            support_z_force[active] = np.clip(380. * height_error - 20. * vertical_speed, -limit, limit)
            torque += jac[:, 2].T @ support_z_force
        allocation = None
        if full_contact_allocator:
            expected = reference_points[left]["support_surfaces"]
            supporting = []
            for k, surface in enumerate(expected):
                if k == swing:
                    continue
                if surface == ground:
                    present = floor_load(model, data, ground, feet[k])
                else:
                    present = names[feet[k]] in loaded_top(model, data, names, surface)
                if present:
                    supporting.append(k)
            if len(supporting) < 3:
                abort = {**rows[-1], "reason": "measured_support_lost"} if rows else {
                    "time_s": float(data.time), "reason": "initial_support_missing", "phase": phase}
                break
            contact_set = tuple(supporting)
            if contact_set != last_contact_set:
                allocator_state = None
                last_contact_set = contact_set
            actual_xyz = data.geom_xpos[feet][supporting].copy()
            actual_xyz[:, 2] -= model.geom_size[np.asarray(feet)[supporting], 0]
            other_torque = KP * (target - data.qpos[7:]) - KD * data.qvel[6:]
            if swing is not None:
                other_torque += jac[swing].T @ foot_force
            if probe_travel_m and phase == "second_tread_hold" and (probe_started or landing_probe_foot not in supporting):
                k = landing_probe_foot
                geom = expected[k]
                position = data.geom_xpos[feet[k]]
                radius = model.geom_size[feet[k], 0]
                if np.any(np.abs(position[:2] - data.geom_xpos[geom, :2]) + radius >= model.geom_size[geom, :2]):
                    abort = {"reason": "probe_outside_tread", "time_s": float(data.time)}
                    break
                probe_started = True
                probe_touchdown = probe_touchdown or k in supporting
                if not probe_touchdown:
                    probe_depth = min(probe_travel_m, probe_depth + .024 * dt)
                desired_foot = foot_refs[left, k].copy()
                desired_foot[2] -= probe_depth
                joints = slice(3 * k, 3 * k + 3)
                adjustment = np.linalg.lstsq(jac[k, :, joints], desired_foot - position, rcond=1e-4)[0]
                lower, upper = model.jnt_range[1 + 3 * k:4 + 3 * k].T
                margin = np.deg2rad(2.)
                target[joints] = np.clip(data.qpos[7:][joints] + np.clip(adjustment, -.12, .12),
                                         lower + margin, upper - margin)
                other_torque = KP * (target - data.qpos[7:]) - KD * data.qvel[6:]
            elif landing_probe and not probe_travel_m and phase == "second_tread_hold" and landing_probe_foot not in supporting:
                # Confirm the new tread with a bounded downward command only
                # in the interior of the expected contact surface.
                k = landing_probe_foot
                surface = model.geom(expected[k])
                position = data.geom_xpos[feet[k]]
                radius = model.geom_size[feet[k], 0]
                if np.all(np.abs(position[:2] - surface.pos[:2]) + radius < surface.size[:2]):
                    desired_z = foot_refs[left, k, 2] - .006
                    velocity_z = full_jac[k, 2] @ data.qvel
                    probe_force_z = float(np.clip(350. * (desired_z - position[2]) - 18. * velocity_z, -12., 0.))
                    other_torque += jac[k, 2] * probe_force_z
            desired_base = (1. - u) * base[left] + u * base[right]
            nominal = vertical_load[supporting]
            torque, allocator_state, allocation = torque_for_support(
                model, data, actual_xyz, jac[supporting], desired_base, desired_vel, target_pitch,
                nominal, other_torque, allocator_state, yaw_ref=reference_yaw,
            )
            if torque is None:
                abort = {**rows[-1], "reason": "support_allocation_solver", **allocation} if rows else {
                    "time_s": float(data.time), "reason": "support_allocation_solver", **allocation}
                break
        elif ((allocate_swing_support and phase == "rear_right_approach_swing")
                or (allocate_hold_support and phase == "support_hold")):
            supporting = [0, 1, 2]
            loaded = loaded_top(model, data, names, tread)
            if not {names[feet[0]], names[feet[1]]} <= loaded or not floor_load(model, data, ground, feet[2]):
                abort = {**rows[-1], "reason": "measured_support_lost"}
                break
            if phase == "support_hold":
                if floor_load(model, data, ground, feet[3]):
                    grounded_rear_right_ticks += 1
                    if grounded_rear_right_ticks >= 3:
                        supporting.append(3)
                else:
                    grounded_rear_right_ticks = 0
            if len(supporting) != last_support_count:
                allocator_state = None
                last_support_count = len(supporting)
            actual_support_xyz = data.geom_xpos[feet][supporting].copy()
            actual_support_xyz[:, 2] -= model.geom_size[np.asarray(feet)[supporting], 0]
            other_torque = KP * (target - data.qpos[7:]) - KD * data.qvel[6:] + jac[3].T @ foot_force
            desired_base = (1. - u) * base[left] + u * base[right]
            torque, allocator_state, allocation = torque_for_support(
                model, data, actual_support_xyz, jac[supporting], desired_base, desired_vel,
                target_pitch, vertical_load[supporting], other_torque, allocator_state,
            )
            if torque is None:
                abort = {**rows[-1], "reason": "support_allocation_solver", **allocation}
                break
        if i * dt < handoff_blend_s:
            torque = curve((previous_command, torque), i * dt / handoff_blend_s)
        data.ctrl[:] = np.clip(torque, -TAU_LIMIT, TAU_LIMIT)
        mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        rotation = quat_to_matrix(data.qpos[3:7])
        tilt = float(np.rad2deg(np.arccos(np.clip(rotation[2, 2], -1., 1.))))
        drift = float(np.linalg.norm(data.qpos[:2] - desired_xy))
        on_tread = loaded_top(model, data, names, tread)
        grounded_rear = all(floor_load(model, data, ground, feet[k]) for k in (2, 3))
        vertical_contacts = {names[g]: 0. for g in feet}
        normal_wrench = np.empty(6)
        for number, contact in enumerate(data.contact[:data.ncon]):
            a, b = (int(g) for g in contact.geom)
            foot = b if a in (ground, tread) else a if b in (ground, tread) else -1
            if foot in names and abs(contact.frame[2]) > .85:
                mujoco.mj_contactForce(model, data, number, normal_wrench)
                vertical_contacts[names[foot]] += float(normal_wrench[0] * abs(contact.frame[2]))
        rows.append({"time_s": float(data.time), "phase": phase,
                     "xyz_m": data.qpos[:3].tolist(), "tilt_deg": tilt, "drift_m": drift,
                     "yaw_rad": float(np.arctan2(rotation[1, 0], rotation[0, 0])),
                     "com_xy_m": data.subtree_com[0, :2].tolist(),
                     "vertical_contacts_n": vertical_contacts,
                     "body_speed_mps": float(np.linalg.norm(data.qvel[:3])),
                     "torque_fraction": float(np.max(np.abs(data.ctrl) / TAU_LIMIT)),
                     "right_foot_feedback_force_n": foot_force.tolist(),
                     "support_z_feedback_force_n": support_z_force.tolist(),
                     "support_allocation": allocation,
                     "tread_feet": sorted(on_tread), "rear_grounded": grounded_rear,
                     "feet_xyz_m": data.geom_xpos[feet].tolist()})
        if full_contact_allocator:
            rows[-1]["probe_force_z_n"] = probe_force_z
            rows[-1]["probe_depth_m"] = probe_depth
            rows[-1]["probe_touchdown"] = probe_touchdown
            rows[-1]["expected_touchdown_surfaces_loaded"] = [
                floor_load(model, data, ground, g) if surface == ground
                else names[g] in loaded_top(model, data, names, surface)
                for g, surface in zip(feet, expected)
            ]
        if observe_frame is not None:
            observe_frame(model, data, rows[-1])
        if tilt > 35. or drift > max_drift or data.qpos[2] < .25:
            abort = rows[-1]
            break
    last = rows[-round(.25 / dt):]
    front = {names[k] for k in feet[:2]}
    stable = abort is None and all(front <= set(r["tread_feet"]) and r["rear_grounded"]
                                   and r["body_speed_mps"] < .05 for r in last)
    all_stable_on_first = abort is None and all(len(r["tread_feet"]) == 4
                                               and r["xyz_m"][0] >= 1.5
                                               and r["body_speed_mps"] < .05 for r in last)
    if abort is None and probe_started and not probe_touchdown:
        abort = {"reason": "probe_no_touchdown", "time_s": float(data.time), "probe_depth_m": probe_depth}
    return {"two_front_feet_stable": stable, "four_feet_stable_on_first": all_stable_on_first,
            "abort": abort, "rows": rows}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--attitude-feedback", action="store_true")
    parser.add_argument("--right-foot-feedback", action="store_true")
    parser.add_argument("--hold-yaw-feedback", action="store_true")
    parser.add_argument("--yaw-feedback-all-phases", action="store_true")
    parser.add_argument("--initial-y-offset-m", type=float, default=0.)
    parser.add_argument("--rear-steps", action="store_true")
    parser.add_argument("--rear-lateral-offset-m", type=float, default=0.)
    parser.add_argument("--rear-approach-only", action="store_true")
    parser.add_argument("--final-hold-s", type=float, default=.75)
    args = parser.parse_args()
    if args.final_hold_s < .25 or args.final_hold_s > 5.0:
        parser.error("final hold must be between 0.25 and 5 seconds")
    model, data, _ = setup(.15, False, 1.2)
    feet = sorted(foot_ids(model))
    ground = next(i for i in range(model.ngeom) if model.geom_type[i] == mujoco.mjtGeom.mjGEOM_PLANE)
    tread = model.geom("measured_tread_0").id
    pitch, points, failed = reference(model, data, feet, ground, tread, args.final_hold_s,
                                      args.rear_steps, args.rear_lateral_offset_m, args.rear_approach_only)
    output = {"reference_points": len(points), "reference_failure": failed,
              "attitude_feedback": args.attitude_feedback, "right_foot_feedback": args.right_foot_feedback,
              "hold_yaw_feedback": args.hold_yaw_feedback, "initial_y_offset_m": args.initial_y_offset_m,
              "yaw_feedback_all_phases": args.yaw_feedback_all_phases, "rear_steps": args.rear_steps,
              "rear_lateral_offset_m": args.rear_lateral_offset_m, "rear_approach_only": args.rear_approach_only}
    if failed is None:
        output["dynamics"] = execute(model, data, feet, ground, tread, pitch, points,
                                     args.attitude_feedback, args.right_foot_feedback, args.hold_yaw_feedback,
                                     args.initial_y_offset_m, args.yaw_feedback_all_phases)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(output, stream, allow_nan=False)
