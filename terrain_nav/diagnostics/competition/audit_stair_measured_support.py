"""Replan the right-rear approach step from measured contacts without resetting simulation."""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from terrain_nav.diagnostics.competition.audit_stair_front_entry import build_reference, curve, execute, reference
from terrain_nav.diagnostics.competition.audit_stair_static_stances import configure, static_load
from terrain_nav.tools.day_stair_staged_support import foot_ids, setup


def replan(model, scratch, feet, start_base, foot_centers, pitch, ground, tread, reseat_front=False,
           balanced_load=False, shift_hold_s=0.):
    surfaces = [tread, tread, ground, ground]
    weight = float(np.sum(model.body_mass) * -model.opt.gravity[2])
    candidates = []
    xs = np.arange(1.17, 1.41, .02) if reseat_front else np.arange(1.25, 1.46, .02)
    ys = np.arange(-.10, .121, .02) if reseat_front else np.arange(0., .131, .02)
    support = (0, 2, 3) if reseat_front else (0, 1, 2)
    for x in xs:
        for y in ys:
            for z in (start_base[2], start_base[2] + .02, start_base[2] + .04):
                base = np.array([x, y, z])
                reason, _ = configure(model, scratch, feet, base, pitch, foot_centers)
                if reason is None:
                    reason, loads = static_load(model, scratch, feet, support, surfaces)
                if reason is None and min(loads["foot_load_n"]) >= .08 * weight:
                    candidates.append((float(np.linalg.norm(base - start_base)), base, loads["foot_load_n"]))
    candidates.sort(key=lambda record: record[0])
    attempts = []
    for _, shift, loads in candidates:
        final_base = np.array([1.35, 0., shift[2]])
        step = ("front_right_reseat", None, 1, 1.4) if reseat_front else ("rear_right_approach_swing", None, 3, 1.6)
        timeline = [("align_to_measured_support", None, None, .5),
                    ("shift_on_measured_support", shift, None, 1.4)]
        if shift_hold_s > 0.:
            timeline.append(("shift_settling_hold", None, None, shift_hold_s))
        timeline.extend([step, ("support_hold", shift if reseat_front else final_base, None, 2.)])
        _, points, failed = build_reference(model, scratch, feet, tread, pitch, start_base.copy(),
                                            foot_centers.copy(), surfaces.copy(), timeline,
                                            balanced_load=balanced_load)
        attempts.append({"shift_xyz_m": shift.tolist(), "nominal_3_foot_load_n": loads, "failure": failed})
        if failed is None:
            return points, attempts, len(candidates)
    return [], attempts, len(candidates)


def front_edge_clearance(model, feet, tread, rows):
    foot_radii = model.geom_size[feet[:2], 0]
    lo = model.geom_pos[tread, 0] - model.geom_size[tread, 0]
    hi = model.geom_pos[tread, 0] + model.geom_size[tread, 0]
    centers = np.asarray([row["feet_xyz_m"][:2] for row in rows])
    return np.min(np.minimum(centers[:, :, 0] - lo, hi - centers[:, :, 0]) - foot_radii, axis=0)


def insert_unload(refs, seconds):
    i = next(k for k, frame in enumerate(refs) if frame["phase"] == "rear_right_approach_swing")
    before, after = refs[i - 1], refs[i]
    np.testing.assert_allclose(before["q"], after["q"], atol=1e-10, rtol=0.)
    steps = round(seconds / .02)
    transfer = []
    for step in range(1, steps + 1):
        frame = {**before, "phase": "rear_right_unload"}
        for key in ("loads", "ff"):
            frame[key] = curve((np.array(before[key]), np.array(after[key])),
                               min(step / (steps * .65), 1.)).tolist()
        transfer.append(frame)
    return refs[:i] + transfer + refs[i:]


def run(stance_xy_feedback=False, reseat_front=False, handoff_blend_s=0., right_front_landing_x=1.63,
        min_handoff_edge_clearance_m=None, balanced_load=False, stance_z_feedback=False,
        shift_hold_s=0., require_rear_swing_ready=False, left_rear_approach_x=1.23, rear_unload_s=0.,
        allocate_swing_support=False, allocate_hold_support=False, state_out=None, observe_frame=None):
    model, data, _ = setup(.15, False, 1.2)
    feet = sorted(foot_ids(model))
    ground = next(i for i in range(model.ngeom) if model.geom_type[i] == mujoco.mjtGeom.mjGEOM_PLANE)
    tread = model.geom("measured_tread_0").id
    pitch, nominal, failure = reference(model, data, feet, ground, tread, 2.0, rear_approach_only=True,
                                        right_front_landing_x=right_front_landing_x,
                                        left_rear_approach_x=left_rear_approach_x)
    boundary = next((i for i, point in enumerate(nominal) if point["phase"] == "shift_to_rear_left_support"), None)
    result = {"right_front_landing_x_m": right_front_landing_x, "left_rear_approach_x_m": left_rear_approach_x}
    if boundary is None:
        return {**result, "reference_failure": failure}
    prefix = execute(model, data, feet, ground, tread, pitch, nominal[:boundary + 1],
                     attitude_feedback=True, right_foot_feedback=True, yaw_feedback_all_phases=True,
                     observe_frame=observe_frame)
    window = prefix["rows"][-round(.25 / model.opt.timestep):]
    edge_margin = front_edge_clearance(model, feet, tread, window)
    stable = prefix["abort"] is None and prefix["two_front_feet_stable"]
    has_margin = min_handoff_edge_clearance_m is None or min(edge_margin) >= min_handoff_edge_clearance_m
    result.update({"min_edge_clearance_m_by_front_foot": edge_margin.tolist(),
                   "handoff_margin_checked": min_handoff_edge_clearance_m,
                   "handoff_eligible": bool(stable and has_margin), "prefix": prefix})
    if not result["handoff_eligible"]:
        return result
    measured = data.geom_xpos[feet].copy()
    expected = np.asarray(nominal[boundary]["target_feet"])
    contact_errors = (measured - expected).tolist()
    boundary_qpos = data.qpos.copy()
    boundary_qvel = data.qvel.copy()
    boundary_time = float(data.time)
    # Keep the measured planar coordinates. The IK targets lie on the known
    # physical support surfaces; use the nominal 1 mm contact compression.
    measured[:, 2] = model.geom_size[feet, 0] - .001 + [.15, .15, 0., 0.]
    scratch = mujoco.MjData(model)
    refs, attempts, eligible = replan(model, scratch, feet, data.qpos[:3], measured, pitch,
                                     ground, tread, reseat_front, balanced_load, shift_hold_s)
    if refs and rear_unload_s > 0. and not reseat_front:
        refs = insert_unload(refs, rear_unload_s)
    np.testing.assert_array_equal(data.qpos, boundary_qpos)
    np.testing.assert_array_equal(data.qvel, boundary_qvel)
    assert data.time == boundary_time
    after = None
    if refs:
        after = execute(model, data, feet, ground, tread, pitch, refs, attitude_feedback=True,
                        right_foot_feedback=True, yaw_feedback_all_phases=True, initialize=False,
                        stance_xy_feedback=stance_xy_feedback, handoff_blend_s=handoff_blend_s,
                        stance_z_feedback=stance_z_feedback, require_rear_swing_ready=require_rear_swing_ready,
                        allocate_swing_support=allocate_swing_support, allocate_hold_support=allocate_hold_support,
                        observe_frame=observe_frame)
        assert abs(after["rows"][0]["time_s"] - boundary_time - model.opt.timestep) < 1e-10
    result.update({
        "nominal_contact_errors_at_handoff_m": contact_errors,
        "boundary_time_s": boundary_time, "static_candidates": eligible,
        "measured_support_xyz_m": measured.tolist(), "plan_attempts": attempts,
        "stance_xy_feedback": stance_xy_feedback, "reseat_front": reseat_front,
        "handoff_blend_s": handoff_blend_s, "balanced_load": balanced_load, "stance_z_feedback": stance_z_feedback,
        "shift_hold_s": shift_hold_s, "require_rear_swing_ready": require_rear_swing_ready,
        "rear_unload_s": rear_unload_s, "allocate_swing_support": allocate_swing_support,
        "allocate_hold_support": allocate_hold_support,
        "replanned_tail": after,
    })
    if state_out is not None and after is not None and after["two_front_feet_stable"]:
        state_out.update(model=model, data=data, feet=feet, ground=ground, first=tread, pitch=pitch)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--stance-xy-feedback", action="store_true")
    parser.add_argument("--reseat-front", action="store_true")
    parser.add_argument("--handoff-blend-s", type=float, default=0.)
    parser.add_argument("--right-front-landing-x-m", type=float, default=1.63)
    parser.add_argument("--min-handoff-edge-clearance-m", type=float)
    parser.add_argument("--balanced-load", action="store_true")
    parser.add_argument("--stance-z-feedback", action="store_true")
    parser.add_argument("--shift-hold-s", type=float, default=0.)
    parser.add_argument("--require-rear-swing-ready", action="store_true")
    parser.add_argument("--left-rear-approach-x-m", type=float, default=1.23)
    parser.add_argument("--rear-unload-s", type=float, default=0.)
    parser.add_argument("--allocate-swing-support", action="store_true")
    parser.add_argument("--allocate-hold-support", action="store_true")
    args = parser.parse_args()
    result = run(args.stance_xy_feedback, args.reseat_front, args.handoff_blend_s,
                 args.right_front_landing_x_m, args.min_handoff_edge_clearance_m, args.balanced_load,
                 args.stance_z_feedback, args.shift_hold_s, args.require_rear_swing_ready,
                 args.left_rear_approach_x_m, args.rear_unload_s, args.allocate_swing_support,
                 args.allocate_hold_support)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, allow_nan=False)
