"""Continue a measured stair climb into a stock-policy platform turn."""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from terrain_nav.adapters.sim_mujoco.controller import PolicyController
from terrain_nav.adapters.sim_mujoco.scenarios import CompetitionParams, SceneParams, compile_scene
from terrain_nav.diagnostics.competition.audit_stair_roundtrip_phase1 import foot_contacts, terrain
from terrain_nav.diagnostics.competition.audit_stair_second_tread import continue_step
from terrain_nav.sim.run_sim import robot_pose


def replant_to_center(model, data, feet, ground, boxes, platform, pitch, step_length):
    surfaces = [platform.id] * 4
    state = {"model": model, "data": data, "feet": feet, "ground": ground, "first": platform.id, "pitch": pitch}
    results = []

    def observe(active_model, active_data, row):
        row["contacts"] = foot_contacts(active_model, active_data, feet, boxes, ground)
        margin = platform.size[:2] - np.abs(active_data.geom_xpos[feet, :2] - platform.pos[:2])
        row["min_foot_clearance_m"] = float((margin - model.geom_size[feet, 0, None]).min())

    order = (0, 1, 2, 3) * (2 if step_length is not None else 1)
    for moving in order:
        target_x = platform.pos[0] - (.04 if moving < 2 else .24)
        if step_length is not None:
            target_x = min(target_x, data.geom_xpos[feet[moving], 0] + step_length)
        target_y = .16 if moving % 2 == 0 else -.16
        result = continue_step(
            state, surfaces, moving, platform.id, observe, False, "center_swing",
            target_x=target_x, include_current_height=True, extra_heights=(-.10, -.08, -.06, -.04, -.02),
            target_y_offset=target_y - data.geom_xpos[feet[moving], 1], prefer_torque_margin=True,
        )
        result["foot"] = moving
        results.append(result)
        stage = result["following_stage"]
        if not stage or not stage["landing_stable"]:
            return results, "center_replant_failed"
        if min(r["min_foot_clearance_m"] for r in stage["rows"]) < 0.:
            return results, "center_edge_clearance"
    return results, None


def turn(source, turn_rate, staged_center=False, step_length=None, advance_margin=.16, save_final=None,
         turn_stop_error=.10, hold_feedback=False, observe_frame=None):
    saved = json.loads(source.read_text(encoding="utf-8"))
    params = (SceneParams(competition=CompetitionParams(**saved["competition"]))
              if saved.get("competition") else None)
    model, data = compile_scene(saved["scene"], params)
    spec = mujoco.mjtState.mjSTATE_INTEGRATION
    integration_state = np.asarray(saved["state"])
    mujoco.mj_setState(model, data, integration_state, spec)
    restored = np.empty_like(integration_state)
    mujoco.mj_getState(model, data, restored, spec)
    np.testing.assert_array_equal(restored, integration_state)
    mujoco.mj_forward(model, data)
    return turn_from_state(saved, model, data, turn_rate, staged_center, step_length, advance_margin,
                           save_final, turn_stop_error, hold_feedback, observe_frame)


def turn_from_state(saved, model, data, turn_rate, staged_center=False, step_length=None, advance_margin=.16,
                    save_final=None, turn_stop_error=.10, hold_feedback=False, observe_frame=None):
    spec = mujoco.mjtState.mjSTATE_INTEGRATION
    feet, ground, boxes, _ = terrain(model, data)
    platform = model.geom("competition_platform")
    if saved["surfaces"] != [platform.id] * 4:
        raise ValueError("turn requires a four-foot platform arrival")
    center_stages = []
    if staged_center:
        center_stages, abort = replant_to_center(model, data, feet, ground, boxes, platform, saved["pitch"], step_length)
        if abort is not None:
            return {"start_time_s": saved["time_s"], "passed": False, "abort": abort,
                    "center_stages": center_stages, "rows": []}
    ctrl = PolicyController(model, data)
    phase = "advance"
    phase_start = data.time
    rows = []
    abort = None
    for _ in range(700):
        x, y, yaw = robot_pose(data)
        elapsed = data.time - phase_start
        error = -np.pi / 2 - yaw
        if phase == "advance" and x >= platform.pos[0] - advance_margin:
            phase, phase_start = "center_hold", data.time
        elif phase == "center_hold" and elapsed >= 1.2:
            phase, phase_start = "turn", data.time
        elif phase == "turn" and error >= -turn_stop_error:
            phase, phase_start = "turn_fine", data.time
        elif phase == "turn_fine" and abs(error) <= .02:
            phase, phase_start = "turn_hold", data.time
        elif phase == "turn_hold" and elapsed >= 1.4:
            break
        vx = .45 if phase == "advance" else 0.
        wz = (-turn_rate if phase == "turn" else
              (float(np.clip(3. * error, -.3, .3)) if phase == "turn_fine" else
               (float(np.clip(4. * error, -.2, .2)) if phase == "turn_hold" and hold_feedback else
                (float(np.clip(-2 * yaw, -.5, .5)) if phase == "advance" else 0.))))
        ctrl.set_command(vx, 0., wz)
        contacts = foot_contacts(model, data, feet, boxes, ground)
        on_platform = [r.get("top", {}).get("geom") == platform.id for r in contacts]
        margins = platform.size[:2] - np.abs(data.geom_xpos[feet, :2] - platform.pos[:2])
        clearance = float((margins - model.geom_size[feet, 0, None]).min())
        speed = float(np.linalg.norm(data.qvel[:3]))
        rows.append({"time_s": float(data.time), "phase": phase, "pose": [float(x), float(y), float(yaw)],
                     "speed_mps": speed, "yaw_rate_rad_s": float(data.qvel[5]),
                     "min_foot_clearance_m": clearance, "contacts": contacts, "platform_support": on_platform,
                     "command": ctrl.command.tolist(), "tilt_deg": ctrl.tilt_deg()})
        if observe_frame is not None:
            observe_frame(model, data, rows[-1])
        if clearance < 0. or ctrl.tilt_deg() > 35. or any(
            r.get("top", {}).get("geom") not in (None, platform.id) or "riser" in r for r in contacts
        ):
            abort = "platform_contact_or_clearance_limit"
            break
        ctrl.step()
    tail = rows[-13:]
    passed = abort is None and len(tail) == 13 and all(
        r["phase"] == "turn_hold" and all(r["platform_support"]) and r["speed_mps"] < .05
        and abs(r["yaw_rate_rad_s"]) < .05 and abs(r["pose"][2] + np.pi / 2) < np.deg2rad(5.)
        for r in tail
    )
    if save_final is not None:
        state = np.empty(mujoco.mj_stateSize(model, spec))
        mujoco.mj_getState(model, data, state, spec)
        with save_final.open("x", encoding="utf-8") as stream:
            json.dump({"scene": saved["scene"], "mujoco_version": mujoco.__version__,
                       "pitch": saved["pitch"], "surfaces": [int(platform.id)] * 4,
                       "state": state.tolist(), "time_s": float(data.time)}, stream)
    return {"start_time_s": saved["time_s"], "turn_rate_rad_s": turn_rate,
            "passed": passed, "abort": abort, "center_stages": center_stages, "rows": rows}


def turn_on_flat(model, data, target_yaw, turn_rate=.65, stop_error=.02, hold_s=1.4,
                 observe_frame=None):
    """Rotate in place on flat ground with the stock policy.

    Mirrors the platform turn's turn -> turn_fine -> turn_hold phases but drops
    the platform-specific clearance checks, so the course can turn 90 degrees
    at the ramp exit before walking through the arch.
    """
    feet, ground, boxes, _ = terrain(model, data)
    wall_ids = {i for i in range(model.ngeom) if model.geom(i).name.startswith("arch_wall")}
    ctrl = PolicyController(model, data)
    phase = "flat_turn"
    phase_start = float(data.time)
    rows = []
    abort = None
    for _ in range(700):
        x, y, yaw = robot_pose(data)
        elapsed = data.time - phase_start
        error = float((target_yaw - yaw + np.pi) % (2 * np.pi) - np.pi)
        if phase == "flat_turn" and abs(error) <= .15:
            phase, phase_start = "flat_turn_fine", data.time
        elif phase == "flat_turn_fine" and (abs(error) <= stop_error
                                            or (elapsed >= 4. and abs(error) <= np.deg2rad(5.))):
            phase, phase_start = "flat_turn_hold", data.time
        elif phase == "flat_turn_hold" and elapsed >= hold_s:
            break
        wz = (turn_rate * float(np.sign(error)) if phase == "flat_turn" else
              (float(np.clip(6. * error, -.5, .5)) if phase == "flat_turn_fine" else
               (float(np.clip(4. * error, -.2, .2)) if phase == "flat_turn_hold" else 0.)))
        ctrl.set_command(0., 0., wz)
        contacts = foot_contacts(model, data, feet, boxes, ground)
        rows.append({"time_s": float(data.time), "phase": phase,
                     "pose": [float(x), float(y), float(yaw)],
                     "yaw_error_rad": error, "speed_mps": float(np.linalg.norm(data.qvel[:3])),
                     "yaw_rate_rad_s": float(data.qvel[5]),
                     "contacts_loaded": [bool(c.get("top")) for c in contacts],
                     "contacts": contacts, "command": ctrl.command.tolist(),
                     "tilt_deg": ctrl.tilt_deg()})
        if observe_frame is not None:
            observe_frame(model, data, rows[-1])
        wall_hit = any(int(c.geom[0]) in wall_ids or int(c.geom[1]) in wall_ids
                       for c in data.contact[:data.ncon])
        if ctrl.tilt_deg() > 35. or data.qpos[2] < .20 or wall_hit:
            abort = "tilt_body_height_or_arch_contact"
            break
        ctrl.step()
    tail = rows[-13:]
    passed = (abort is None and len(tail) == 13 and all(
        r["phase"] == "flat_turn_hold" and all(r["contacts_loaded"]) and r["speed_mps"] < .05
        and abs(r["yaw_rate_rad_s"]) < .05 and abs(r["yaw_error_rad"]) < np.deg2rad(5.)
        for r in tail))
    return {"target_yaw_rad": float(target_yaw), "turn_rate_rad_s": turn_rate,
            "passed": passed, "abort": abort,
            "yaw_error_deg": (float(abs(rows[-1]["yaw_error_rad"]) * 180. / np.pi)
                              if rows else None),
            "rows": rows}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("arrival", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--turn-rate", type=float, default=.65)
    parser.add_argument("--staged-center", action="store_true")
    parser.add_argument("--center-step-length", type=float)
    parser.add_argument("--advance-margin", type=float, default=.16)
    parser.add_argument("--save-final", type=Path)
    parser.add_argument("--turn-stop-error", type=float, default=.10)
    parser.add_argument("--hold-feedback", action="store_true")
    args = parser.parse_args()
    result = turn(args.arrival, args.turn_rate, args.staged_center, args.center_step_length,
                  advance_margin=args.advance_margin, save_final=args.save_final,
                  turn_stop_error=args.turn_stop_error, hold_feedback=args.hold_feedback)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, allow_nan=False)
    print(result["passed"], result["abort"], result["rows"][-1:], flush=True)
