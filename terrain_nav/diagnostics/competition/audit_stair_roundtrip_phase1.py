"""Isolated speed and first-descent diagnostics on the symmetric stair course."""

import argparse
from collections import Counter
import json
from pathlib import Path

import mujoco
import numpy as np

from terrain_nav.adapters.sim_mujoco.controller import PolicyController, quat_to_matrix, reset_for_policy
from terrain_nav.adapters.sim_mujoco.scenarios import SceneParams, compile_scene
from terrain_nav.diagnostics.competition.audit_stair_front_entry import build_reference, execute
from terrain_nav.diagnostics.competition.audit_stair_second_tread import continue_step
from terrain_nav.sim.run_sim import robot_pose
from terrain_nav.tools.day_stair_staged_support import foot_ids


PARAMS = SceneParams(stair_rise=.064)
TOP_X = PARAMS.start_x + PARAMS.stair_count * PARAMS.stair_tread
TOP_Z = PARAMS.stair_count * PARAMS.stair_rise
FIRST_DROP_X = TOP_X + PARAMS.stair_platform_length + PARAMS.stair_tread
EXIT_X = FIRST_DROP_X + (PARAMS.stair_count - 1) * PARAMS.stair_tread


def terrain(model, data):
    feet = sorted(foot_ids(model))
    floor = next(i for i in range(model.ngeom) if model.geom_type[i] == mujoco.mjtGeom.mjGEOM_PLANE)
    boxes = {i for i in range(model.ngeom) if model.geom_bodyid[i] == 0
             and model.geom_type[i] == mujoco.mjtGeom.mjGEOM_BOX}
    top = {i for i in boxes if np.isclose(data.geom_xpos[i, 2] + model.geom_size[i, 2], TOP_Z)}
    return feet, floor, boxes, top


def stair_platform_boxes(model, boxes):
    """Keep only the competition stair/platform geoms.

    ``competition_arena`` and ``competition_course`` also contain fences and
    arch walls, which are boxes too; the stair schedule must not treat them as
    treads.
    """
    named = {i for i in boxes if model.geom(i).name.startswith(("stair_", "competition_platform"))}
    return named or boxes


def foot_contacts(model, data, feet, boxes, floor):
    result = [{} for _ in feet]
    force = np.zeros(6)
    for i, contact in enumerate(data.contact[:data.ncon]):
        a, b = map(int, contact.geom)
        if b in feet:
            a, b = b, a
        if a not in feet or (b not in boxes and b != floor):
            continue
        mujoco.mj_contactForce(model, data, i, force)
        if force[0] <= 1.:
            continue
        kind = "top" if abs(contact.frame[2]) > .85 else "riser"
        edge = None
        if b in boxes and kind == "top":
            edge = float(np.min(model.geom_size[b, :2] - np.abs(contact.pos[:2] - data.geom_xpos[b, :2])))
        slot = result[feet.index(a)].setdefault(kind, {"geom": b, "force_n": 0., "edge_m": edge})
        slot["force_n"] += float(force[0])
        if edge is not None and slot["edge_m"] is not None:
            slot["edge_m"] = min(slot["edge_m"], edge)
    return result


def ascent(mode, y, yaw, *, roundtrip=False, start_on_platform=False):
    model, data = compile_scene("stairs_symmetric", PARAMS)
    reset_for_policy(model, data, (FIRST_DROP_X - .70 if start_on_platform else 0., y))
    if start_on_platform:
        data.qpos[2] += TOP_Z
    data.qpos[3:7] = [np.cos(yaw / 2), 0., 0., np.sin(yaw / 2)]
    mujoco.mj_forward(model, data)
    controller = PolicyController(model, data)
    feet, floor, boxes, top = terrain(model, data)
    rows, stopped, stable = [], False, 0
    max_stage, hold_until = 0, 0.
    outcome = "timeout"
    goal_x = EXIT_X + .65 if roundtrip else 4.
    for _ in range(2000 if roundtrip else 1250):
        x, lateral, heading = robot_pose(data)
        stopped = stopped or x >= goal_x - .15
        speed = .65 if x < 1.10 else (1.20 if mode in ("baseline", "slow_descent") else .85)
        if mode == "slow_entry" and x >= 1.65:
            speed = 1.20
        if mode == "slow_descent" and x >= FIRST_DROP_X - .32:
            speed = .65
        if stopped or data.time < hold_until:
            vx, vy, wz = 0., 0., 0.
        else:
            vx, vy, wz = speed, np.clip(-.7 * lateral, -.22, .22), np.clip(-2 * heading - 1.5 * lateral, -.9, .9)
        controller.set_command(vx, vy, wz)
        controller.step()
        mujoco.mj_forward(model, data)
        pose = robot_pose(data)
        contacts = foot_contacts(model, data, feet, boxes, floor)
        support = [c["top"]["geom"] for c in contacts if "top" in c]
        levels = [round((data.geom_xpos[g, 2] + model.geom_size[g, 2]) / PARAMS.stair_rise) if g in boxes else 0
                  for g in support]
        if mode == "confirm_and_pause" and len(levels) == 4 and min(levels) > max_stage and not stopped:
            max_stage = min(levels)
            hold_until = float(data.time) + .20
        actual_speed = float(np.linalg.norm(data.qvel[:2]))
        tilt = float(np.rad2deg(np.arccos(np.clip(quat_to_matrix(data.qpos[3:7])[2, 2], -1., 1.))))
        rows.append({"time_s": float(data.time), "pose": pose.tolist(), "speed_mps": actual_speed,
                     "tilt_deg": tilt, "contacts": contacts})
        allowed_surfaces = {floor} if roundtrip else top
        good = (stopped and len(support) == 4 and all(g in allowed_surfaces for g in support) and actual_speed < .05
                and np.linalg.norm(pose[:2] - [goal_x, 0.]) < .15 and abs(pose[2]) < np.deg2rad(10.))
        stable = stable + 1 if good else 0
        if stable >= 151:
            outcome = "passed"
            break
        if tilt > 49.:
            outcome = "tilt_limit"
            break
        if abs(pose[1]) >= PARAMS.stair_width / 2 - .17:
            outcome = "lateral_exit"
            break
        if not stopped and len(rows) > 300 and pose[0] - rows[-251]["pose"][0] < .04:
            outcome = "stalled"
            break
    return {"mode": mode, "start_y_m": y, "start_yaw_deg": float(np.rad2deg(yaw)), "outcome": outcome,
            "max_x_m": max(row["pose"][0] for row in rows), "rows": rows}


def advance_supported(state, surfaces, observe, up_entry, lift_transfer=False):
    model, data, feet = (state[key] for key in ("model", "data", "feet"))
    start = data.qpos[:3].copy()
    targets = data.geom_xpos[feet].copy()
    targets[:, 2] = [(0. if g == state["ground"] else model.geom_pos[g, 2] + model.geom_size[g, 2])
                     + model.geom_size[f, 0] - .001
                     for f, g in zip(feet, surfaces)]
    scratch = mujoco.MjData(model)
    transfers = ((.05, .05),) if lift_transfer else tuple(
        (distance, .025 if up_entry else -.025) for distance in (.10, .075, .05)
    )
    for distance, height in transfers:
        finish = start + np.array([distance, 0., height])
        pitch, refs, deny = build_reference(model, scratch, feet, state["first"], state["pitch"], start,
                                            targets, surfaces, [("transfer_on_four", finish, None, 1.5),
                                                                ("hold_transfer", None, None, .5)], balanced_load=True)
        if deny is None:
            result = execute(model, data, feet, state["ground"], state["first"], pitch, refs,
                             initialize=False, full_contact_allocator=True, observe_frame=observe)
            window = result["rows"][-50:]
            result["landing_stable"] = (not result["abort"] and len(window) == 50 and all(
                all(r["expected_touchdown_surfaces_loaded"]) and r["body_speed_mps"] < .05 for r in window))
            return result
    return {"abort": {"reason": "no_static_four_foot_transfer"}}


def first_descent(probe, foot, start_y, height_error=0., chain=False, rear_prestep=False,
                  probe_travel_m=0., up_entry=False, transfer=False, interleave=False, ascent_levels=1,
                  rear_before_front=False, ascent_approach=False, ascent_lower_shift=False,
                  ascent_torque_margin=False, ascent_rear_offset=0., ascent_backshift=False,
                  descent_hover=False, ascent_handoff_yaw=False, descent_rear_depth=.050,
                  competition_entry=False, competition_scene="competition_stairs", lift_transfer=False,
                  left_rear_offset=0., competition_yaw=False, ascent_all_level_offsets=False,
                  final_rear_offset=0., final_centered=False, final_front_x=2.76,
                  final_rear_x=2.59, final_front_y=.16, final_rear_y=.16,
                  measured_yaw_all=False, stage13_measured_yaw=True,
                  final_platform_measured_yaw=True, start_yaw=0., start_x_offset=0.,
                  competition_params=None, platform_rise_limit=None, checkpoint=None,
                  observe_frame=None):
    scene_params = (SceneParams(stair_rise=PARAMS.stair_rise, competition=competition_params)
                    if competition_params is not None else PARAMS)
    model, data = compile_scene(competition_scene if competition_entry else "stairs_symmetric", scene_params)
    mujoco.mj_forward(model, data)
    feet, floor, boxes, tops = terrain(model, data)
    if competition_entry:
        boxes = stair_platform_boxes(model, boxes)
    if up_entry:
        upper = platform = floor
        lower = min(boxes, key=lambda g: data.geom_xpos[g, 0])
        edge = float(data.geom_xpos[lower, 0] - model.geom_size[lower, 0])
    else:
        upper = max(tops, key=lambda g: data.geom_xpos[g, 0])
        platform = max(tops, key=lambda g: model.geom_size[g, 0])
        lower = min((g for g in boxes if data.geom_xpos[g, 0] > FIRST_DROP_X), key=lambda g: data.geom_xpos[g, 0])
        edge = FIRST_DROP_X
    x = edge - .24 + start_x_offset
    start_height = 0. if up_entry else TOP_Z
    base = np.array([x, start_y, start_height + .34])
    positions = np.c_[x + np.array([.17, .17, -.20, -.20]), start_y + np.array([.16, -.16, .16, -.16]),
                      start_height + model.geom_size[feet, 0] - .001]
    surfaces = [upper, upper, platform, platform]
    initial_yaw = start_yaw if start_yaw else None
    pitch, refs, deny = build_reference(model, mujoco.MjData(model), feet, upper, 0., base, positions, surfaces,
                                        [("initial_hold", None, None, 1.)], balanced_load=True,
                                        reference_yaw=initial_yaw)
    if deny:
        return {"probe": probe, "foot": foot, "start_y_m": start_y, "initial_rejection": deny}
    def observe(active_model, active_data, row):
        row["contacts"] = foot_contacts(active_model, active_data, feet, boxes, floor)
        if observe_frame is not None:
            observe_frame(active_model, active_data, row)

    initial = execute(model, data, feet, floor, upper, pitch, refs, full_contact_allocator=True,
                      reference_yaw=initial_yaw, observe_frame=observe)
    if initial["abort"]:
        return {"probe": probe, "foot": foot, "start_y_m": start_y, "initial_rejection": initial["abort"]}
    state = {"model": model, "data": data, "feet": feet, "ground": floor, "first": upper, "pitch": pitch}

    results = []
    schedule = [(rear, upper, edge - .13) for rear in (2, 3)] if rear_before_front else []
    schedule.append((foot, lower, edge + .095))
    if chain:
        schedule.append((1 - foot, lower, edge + .095))
        if interleave:
            for rear in (2, 3):
                schedule.extend(((rear, upper, edge - .13), (rear, lower, edge + .050)))
        elif rear_prestep:
            schedule.extend((rear, upper, edge - .13) for rear in (2, 3))
            schedule.extend((rear, lower, edge + .050) for rear in (2, 3))
        else:
            schedule.extend((rear, lower, edge + .050) for rear in (2, 3))
    transfer_points = (4,) if rear_before_front else ((3, 5) if interleave else (2,))
    expected_steps = len(schedule) + (
        sum(1 for point in transfer_points if point < len(schedule)) if transfer else 0)
    for index, (moving, destination, target_x) in enumerate(schedule):
        if transfer and index in transfer_points:
            shifted = advance_supported(state, surfaces, observe, up_entry)
            results.append({"foot": None, "following_stage": shifted})
            if not shifted.get("landing_stable"):
                break
        rear_hover = descent_hover and index == 3
        if rear_hover:
            front = moving - 2
            prep = continue_step(state, surfaces, front, surfaces[front], observe, probe, "down_forefoot_prestep",
                                 target_x=edge + .165, descent=True)
            prep.update(foot=front, destination_geom=surfaces[front])
            results.append(prep)
            if not (prep.get("following_stage") or {}).get("landing_stable"):
                break
            target_x = edge + descent_rear_depth
        result = continue_step(state, surfaces, moving, destination, observe, probe, "first_descent_swing",
                               target_x=target_x, descent=not up_entry, actual_tread_drop_m=height_error,
                               probe_travel_m=probe_travel_m, forward_extension=rear_hover,
                               landing_hover_x_offset=.03 if rear_hover else 0.)
        result.update(foot=moving, destination_geom=destination)
        results.append(result)
        if not (result.get("following_stage") or {}).get("landing_stable"):
            break
        surfaces[moving] = destination
    if (up_entry and ascent_levels > 1 and len(results) == expected_steps
            and all((stage.get("following_stage") or {}).get("landing_stable") for stage in results)):
        treads = sorted(boxes, key=lambda g: data.geom_xpos[g, 0])[:ascent_levels]
        platform_geom = model.geom("competition_platform").id if competition_entry else None
        for current, destination in zip(treads, treads[1:]):
            edge = float(data.geom_xpos[destination, 0] - model.geom_size[destination, 0])
            sequence = [(foot, destination, edge + .095), (1 - foot, destination, edge + .095),
                        (None, None, None), (2, current, edge - .13), (3, current, edge - .13),
                        (2, destination, edge + .050), (3, destination, edge + .050)]
            if final_centered and destination == platform_geom:
                sequence = [(foot, destination, final_front_x), (1 - foot, destination, final_front_x),
                            (None, None, None), (2, current, edge - .13), (3, current, edge - .13),
                            (2, destination, final_rear_x), (3, destination, final_rear_x)]
            if ascent_approach:
                sequence = [(foot, current, edge - .075), (1 - foot, current, edge - .075)] + sequence
            if checkpoint is not None and destination == platform_geom:
                checkpoint("platform_entry", state, surfaces)
            for moving, surface, target_x in sequence:
                if moving is None:
                    result = {"following_stage": advance_supported(state, surfaces, observe, True, lift_transfer)}
                else:
                    use_measured_yaw = (
                        len(treads) > 1 and current == treads[1] and moving == 3 and (
                            (ascent_handoff_yaw and surface == current)
                            or (competition_yaw and surface == destination)
                        )
                    ) or (competition_yaw and stage13_measured_yaw and current == treads[0] and moving == 2) \
                      or (competition_yaw and final_platform_measured_yaw
                          and destination == platform_geom and moving == 3)
                    target_offset = 0.
                    if final_centered and surface == platform_geom:
                        target_y = (final_front_y if moving == 0 else -final_front_y) if moving < 2 else (
                            final_rear_y if moving == 2 else -final_rear_y)
                        target_offset = target_y - float(data.geom_xpos[feet[moving], 1])
                    elif surface == destination and (current == treads[0] or ascent_all_level_offsets):
                        target_offset = {2: left_rear_offset, 3: -ascent_rear_offset}.get(moving, 0.)
                    elif destination == platform_geom and moving == 3:
                        target_offset = final_rear_offset
                    result = continue_step(state, surfaces, moving, surface, observe, probe, "ascent_swing",
                                           target_x=target_x, descent=False,
                                           include_current_height=surface == current,
                                           extra_heights=(-.12, -.10, -.08, -.06, -.04, -.02, 0.)
                                           if ascent_lower_shift else (),
                                           prefer_torque_margin=ascent_torque_margin,
                                           target_y_offset=target_offset,
                                           backshift=ascent_backshift and current != treads[0],
                                           preserve_measured_yaw=use_measured_yaw or measured_yaw_all,
                                           max_shift_rise=platform_rise_limit
                                           if destination == platform_geom and moving == foot
                                           and surface == destination else None)
                result.update(foot=moving, destination_geom=surface)
                results.append(result)
                if not (result.get("following_stage") or {}).get("landing_stable"):
                    break
                if moving is not None:
                    surfaces[moving] = surface
            else:
                if checkpoint is not None and destination == platform_geom:
                    checkpoint("platform_arrival", state, surfaces)
                continue
            break
    return {"probe": probe, "foot": foot, "start_y_m": start_y, "landing_height_error_m": height_error,
            "steps": results, **results[0]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("suite", choices=("ascent", "ascent_entry", "ascent_transfer", "ascent_multilevel", "ascent_multilevel_approach", "descent", "probe_drop", "probe_search", "descent_chain", "descent_prestep", "descent_transfer", "descent_interleave", "descent_rear_before_front",
                                          "stock_roundtrip", "stock_descent", "ascent_multilevel_lower_shift",
                                          "ascent_multilevel_torque_margin", "ascent_multilevel_rear_clearance",
                                          "ascent_multilevel_backshift", "ascent_multilevel_handoff_yaw",
                                          "descent_interleave_hover", "descent_interleave_deeper",
                                          "competition_first_tread", "competition_second_tread",
                                          "competition_second_tread_lift", "competition_second_tread_clearance",
                                          "competition_ascent_full", "competition_ascent_yaw"))
    parser.add_argument("output", type=Path)
    parser.add_argument("--lead-foot", type=int, choices=(0, 1), help="single lead foot for the full competition ascent")
    args = parser.parse_args()
    if args.lead_foot is not None and args.suite != "competition_ascent_full":
        parser.error("--lead-foot requires competition_ascent_full")
    offsets = ((0., 0.), (-.025, -3.), (-.025, 3.), (.025, -3.), (.025, 3.))
    if args.suite in ("ascent", "stock_roundtrip", "stock_descent"):
        if args.suite == "stock_roundtrip":
            results = [ascent(mode, 0., 0., roundtrip=True) for mode in ("baseline", "slow_descent")]
        elif args.suite == "stock_descent":
            results = [ascent(mode, y, np.deg2rad(yaw), roundtrip=True, start_on_platform=True)
                       for mode in ("baseline", "slow_descent") for y, yaw in offsets]
        else:
            results = [ascent(mode, y, np.deg2rad(yaw))
                       for mode in ("baseline", "moderate", "slow_entry", "confirm_and_pause")
                       for y, yaw in offsets]
        for mode in dict.fromkeys(row["mode"] for row in results):
            print(mode, dict(Counter(row["outcome"] for row in results if row["mode"] == mode)), flush=True)
    elif args.suite == "descent":
        results = [first_descent(probe, foot, y) for probe in (False, True) for foot in (0, 1)
                   for y in (0., -.025, .025)]
    elif args.suite == "probe_drop":
        results = [first_descent(probe, 0, 0., error) for error in (.006, .010) for probe in (False, True)]
    elif args.suite == "probe_search":
        results = [first_descent(True, 0, y, error, probe_travel_m=.018)
                   for error, y in ((0., 0.), (.006, 0.), (.010, 0.), (.010, -.025), (.010, .025), (.028, 0.))]
    elif args.suite.startswith("competition_"):
        second = args.suite != "competition_first_tread"
        yaw_handoff = args.suite == "competition_ascent_yaw"
        full = yaw_handoff or args.suite == "competition_ascent_full"
        clearance_left = full or args.suite == "competition_second_tread_clearance"
        lift = clearance_left or args.suite == "competition_second_tread_lift"
        leads = (1,) if yaw_handoff else ((args.lead_foot or 0,) if lift else (0, 1))
        results = [first_descent(True, foot, 0., chain=True, up_entry=True, rear_prestep=True,
                                 transfer=True, competition_entry=True, ascent_levels=4 if full else (2 if second else 1),
                                 ascent_lower_shift=second, ascent_torque_margin=second,
                                 ascent_rear_offset=.05 if second else 0., lift_transfer=lift,
                                 left_rear_offset=.05 if clearance_left else 0., ascent_backshift=full,
                                 competition_yaw=yaw_handoff)
                   for foot in leads]
    elif args.suite == "ascent_entry" or args.suite == "ascent_transfer" or args.suite.startswith("ascent_multilevel"):
        transfer = args.suite != "ascent_entry"
        levels = PARAMS.stair_count if args.suite.startswith("ascent_multilevel") else 1
        backshift = args.suite in ("ascent_multilevel_backshift", "ascent_multilevel_handoff_yaw")
        clearance = backshift or args.suite == "ascent_multilevel_rear_clearance"
        torque_margin = clearance or args.suite == "ascent_multilevel_torque_margin"
        results = [first_descent(True, foot, 0., chain=True, up_entry=True,
                                 rear_prestep=transfer, transfer=transfer, ascent_levels=levels,
                                 ascent_approach=args.suite == "ascent_multilevel_approach",
                                 ascent_lower_shift=torque_margin or args.suite == "ascent_multilevel_lower_shift",
                                 ascent_torque_margin=torque_margin,
                                 ascent_rear_offset=.05 if clearance else 0.,
                                 ascent_backshift=backshift,
                                 ascent_handoff_yaw=args.suite == "ascent_multilevel_handoff_yaw")
                   for foot in ((0,) if levels > 1 else (0, 1))]
    else:
        hover = args.suite in ("descent_interleave_hover", "descent_interleave_deeper")
        results = [first_descent(True, foot, 0., chain=True, rear_prestep=args.suite == "descent_prestep",
                                 transfer=hover or args.suite in ("descent_transfer", "descent_interleave",
                                                                 "descent_rear_before_front"),
                                 interleave=hover or args.suite == "descent_interleave",
                                 rear_before_front=args.suite == "descent_rear_before_front",
                                 descent_hover=hover,
                                 descent_rear_depth=.055 if args.suite == "descent_interleave_deeper" else .050)
                   for foot in (0, 1)]
    if args.suite not in ("ascent", "stock_roundtrip", "stock_descent"):
        for case in results:
            stages = [r.get("following_stage") or {} for r in case.get("steps", [])]
            print(case["probe"], case["foot"], case.get("landing_height_error_m"),
                  [(stage.get("landing_stable"), stage.get("abort", {}).get("reason") if stage.get("abort") else None,
                    sum(r.get("probe_force_z_n", 0.) < 0. for r in stage.get("rows", []))) for stage in stages],
                  case.get("initial_rejection"), flush=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(results, stream, allow_nan=False)


if __name__ == "__main__":
    main()
