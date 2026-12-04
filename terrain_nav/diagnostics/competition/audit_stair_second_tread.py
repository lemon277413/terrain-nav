"""Continue from the measured rear-approach state into the second tread."""

import argparse
import json
from collections import Counter
from pathlib import Path

import mujoco
import numpy as np

from terrain_nav.diagnostics.competition.audit_stair_front_entry import build_reference, execute
from terrain_nav.diagnostics.competition.audit_stair_measured_support import run
from terrain_nav.diagnostics.competition.audit_stair_static_stances import configure, static_load


def replan_step(model, feet, start, pitch, foot_xyz, surfaces, swing_foot, destination,
                step="front_left_second_swing", target_x=None, target_pitch=None,
                include_current_height=False, descent=False, *, screening=None, extra_heights=(),
                target_y_offset=0., penetration_pairs=None, prefer_torque_margin=False, backshift=False,
                forward_extension=False, landing_hover_x_offset=0., reference_yaw=None,
                max_shift_rise=None, swing_lift=.035):
    scratch = mujoco.MjData(model)
    support = tuple(i for i in range(4) if i != swing_foot)
    dest_geom = model.geom(destination)
    is_ground = dest_geom.type[0] == mujoco.mjtGeom.mjGEOM_PLANE
    tread_height = 0. if is_ground else dest_geom.pos[2] + dest_geom.size[2]
    dest_x = dest_geom.pos[0] if target_x is None else target_x
    goal = np.array([dest_x, foot_xyz[swing_foot, 1] + target_y_offset,
                     tread_height + model.geom_size[feet[swing_foot], 0] - .001])
    end_feet = foot_xyz.copy()
    end_feet[swing_foot] = goal
    ground_weight = float(np.sum(model.body_mass) * -model.opt.gravity[2])
    planning_pitch = pitch if target_pitch is None else target_pitch
    options = []
    heights = np.arange(.02, .151, .03)
    if include_current_height:
        heights = np.r_[0., heights]
    x_offsets = np.arange(-.06, .121, .02) if descent else np.arange(0., .241, .02)
    if backshift and not descent:
        x_offsets = np.r_[np.arange(-.10, -.001, .02), x_offsets]
    if forward_extension and descent:
        x_offsets = np.r_[x_offsets, np.arange(.14, .241, .02)]
    y_candidates = start[1] + np.arange(-.14, .141, .02) if descent else np.arange(-.14, .121, .02)
    if descent:
        heights = np.arange(-.06, .021, .02)
    heights = sorted({round(float(height), 8) for height in (*heights, *extra_heights)})
    if max_shift_rise is not None:
        heights = [height for height in heights if height <= max_shift_rise]
    counts = Counter()
    for x in start[0] + x_offsets:
        for y in y_candidates:
            for z in start[2] + heights:
                base = np.array([x, y, z])
                for contact_set, feet_target in (("before", foot_xyz), ("after", end_feet)):
                    reason, _ = configure(model, scratch, feet, base, planning_pitch, feet_target,
                                          reference_yaw=reference_yaw)
                    if reason is not None:
                        counts[f"{contact_set}_{reason}"] += 1
                        break
                if reason is not None:
                    continue
                reason, load = static_load(model, scratch, feet, support, surfaces)
                if reason is not None:
                    counts[reason] += 1
                    if reason == "penetration" and penetration_pairs is not None:
                        pairs = set()
                        for contact in scratch.contact[:scratch.ncon]:
                            if contact.dist < -.003:
                                a, b = sorted(int(g) for g in contact.geom)
                                pairs.add(f"{a}:{b}")
                        penetration_pairs.update(pairs)
                elif min(load["foot_load_n"]) < .08 * ground_weight:
                    counts["insufficient_support_reserve"] += 1
                else:
                    counts["static_candidate"] += 1
                    distance = float(np.linalg.norm(base - start))
                    torque_fraction = load["max_static_torque_fraction_of_limit"]
                    options.append((distance, base, load["foot_load_n"], torque_fraction))
    if screening is not None:
        screening.update(counts)
    attempts = []
    def rank(option):
        distance, _, _, torque_fraction = option
        return (torque_fraction, distance) if prefer_torque_margin else (distance,)

    for _, base, loads, torque_fraction in sorted(options, key=rank):
        timeline = [("hold_current_support", None, None, .35),
                    ("shift_for_second_tread", base, None, 1.5),
                    ("settle_before_swing", None, None, .5),
                    (step, None, swing_foot, 1.8),
                    ("second_tread_hold", None, None, 1.5)]
        _, refs, fail = build_reference(model, scratch, feet, destination, pitch, start.copy(), foot_xyz.copy(),
                                        list(surfaces), timeline, balanced_load=True,
                                        landing_by_phase={step: (goal, destination)},
                                        pitch_by_phase={"shift_for_second_tread": planning_pitch}, clear_takeoff=descent,
                                        landing_hover_x_offset=landing_hover_x_offset, reference_yaw=reference_yaw,
                                        swing_lift=swing_lift)
        attempts.append({"base_xyz_m": base.tolist(), "three_support_load_n": loads,
                         "static_torque_fraction": torque_fraction, "failure": fail})
        if fail is None:
            return refs, attempts
    return [], attempts


def continue_step(state, surfaces, swing_index, destination, observe_frame, landing_probe, step,
                  target_x=None, target_pitch=None, include_current_height=False, descent=False,
                  actual_tread_drop_m=0., probe_travel_m=0., extra_heights=(), prefer_torque_margin=False,
                  target_y_offset=0., backshift=False, forward_extension=False, landing_hover_x_offset=0.,
                  preserve_measured_yaw=False, max_shift_rise=None, swing_lift=.035):
    model, data, feet = (state[k] for k in ("model", "data", "feet"))
    ground, first_geom, pitch = (state[k] for k in ("ground", "first", "pitch"))
    begin = float(data.time)
    qpos, qvel = data.qpos.copy(), data.qvel.copy()
    foot_xyz = data.geom_xpos[feet].copy()
    surface_z = [0. if g == ground else model.geom_pos[g, 2] + model.geom_size[g, 2] for g in surfaces]
    foot_xyz[:, 2] = model.geom_size[feet, 0] - .001 + np.asarray(surface_z)
    reference_yaw = None
    if preserve_measured_yaw:
        w, x, y, z = data.qpos[3:7]
        reference_yaw = float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    screening = {}
    refs, attempts = replan_step(model, feet, data.qpos[:3], pitch, foot_xyz, surfaces,
                                 swing_index, destination, step, target_x, target_pitch, include_current_height, descent,
                                 screening=screening, extra_heights=extra_heights,
                                 prefer_torque_margin=prefer_torque_margin, target_y_offset=target_y_offset,
                                 backshift=backshift, forward_extension=forward_extension,
                                 landing_hover_x_offset=landing_hover_x_offset, reference_yaw=reference_yaw,
                                 max_shift_rise=max_shift_rise, swing_lift=swing_lift)
    np.testing.assert_array_equal(data.qpos, qpos)
    np.testing.assert_array_equal(data.qvel, qvel)
    assert data.time == begin
    result = {"hand_off_time_s": begin, "start_base_xyz_m": data.qpos[:3].tolist(),
              "start_feet_xyz_m": foot_xyz.tolist(), "start_surfaces": list(map(int, surfaces)),
              "posture_screening": screening,
              "reference_yaw_rad": reference_yaw,
              "attempts": attempts, "following_stage": None, "landing_probe": landing_probe}
    if refs:
        if actual_tread_drop_m:
            model.geom_pos[destination, 2] -= actual_tread_drop_m
            mujoco.mj_forward(model, data)
        r = execute(model, data, feet, ground, first_geom, pitch, refs, initialize=False,
                    handoff_blend_s=.35, full_contact_allocator=True, observe_frame=observe_frame,
                    landing_probe=landing_probe, landing_probe_foot=swing_index, probe_travel_m=probe_travel_m,
                    reference_yaw=reference_yaw)
        if r["rows"]:
            assert abs(r["rows"][0]["time_s"] - begin - model.opt.timestep) < 1e-10
        window = r["rows"][-50:]
        r["landing_stable"] = (r["abort"] is None and len(window) == 50 and all(
            row["phase"] == "second_tread_hold" and all(row["expected_touchdown_surfaces_loaded"])
            and row["body_speed_mps"] < .05 for row in window))
        result["following_stage"] = r
        if r["landing_stable"] and target_pitch is not None:
            state["pitch"] = target_pitch
    return result


def run_second(observe_frame=None, landing_probe=False, state_out=None):
    state = {}
    first = run(
        handoff_blend_s=.5, right_front_landing_x=1.67, min_handoff_edge_clearance_m=.005,
        shift_hold_s=.5, require_rear_swing_ready=True, left_rear_approach_x=1.09, rear_unload_s=.8,
        allocate_swing_support=True, allocate_hold_support=True, state_out=state, observe_frame=observe_frame,
    )
    assert state
    ground, first_geom = (state[k] for k in ("ground", "first"))
    second = state["model"].geom("measured_tread_1").id
    surfaces = [first_geom, first_geom, ground, ground]
    result = continue_step(state, surfaces, 0, second, observe_frame, landing_probe, "front_left_second_swing")
    r = result["following_stage"]
    if r is not None:
        r["left_front_stable_on_second"] = r["landing_stable"]
        if r["landing_stable"] and state_out is not None:
            state_out.update(state, second=second, surfaces=[second, first_geom, ground, ground])
    return {**result, "prefix": first}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--landing-probe", action="store_true")
    args = parser.parse_args()
    result = run_second(landing_probe=args.landing_probe)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, allow_nan=False)
