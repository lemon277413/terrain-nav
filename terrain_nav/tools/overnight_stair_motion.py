"""Overnight stair-motion contact probe, v2 (read-only, MuJoCo only).

Per PHYSICS SUBSTEP (5 ms) contact evidence, with a >1 N normal-load filter and
per-foot force attribution. Separates the first-step entrance crossing from
later events (side exit / fall at the top):

  * tread  = first-step box, |n_z| > 0.5, contact z within 5 cm of the top
  * riser  = first-step box, |n_z| < 0.6, |n_x| > 0.6, x within 5 cm of 1.5
  * crossing window = first force-bearing first-step tread contact until the
    body reaches x > 1.8 (or the run ends)

No production code, policy or scene default is modified.

Run:
    python -m terrain_nav.tools.overnight_stair_motion --output <night>/p2_v2.json
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "glfw")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from terrain_nav.adapters.sim_mujoco.controller import (  # noqa: E402
    PolicyController,
    quat_to_matrix,
    reset_for_policy,
)
from terrain_nav.adapters.sim_mujoco.scenarios import SceneParams, compile_scene  # noqa: E402

FORCE_MIN = 1.0  # N, "有效法向负载" floor


def foot_map(model):
    out = {}
    for gid in range(model.ngeom):
        body = model.body(model.geom_bodyid[gid]).name
        if "calf" in body:
            side = "L" if "left" in body else "R"
            end = "F" if "front" in body else "R"
            out[gid] = f"{end}{side}"
    return out


def step_geoms(model):
    rows = []
    for gid in range(model.ngeom):
        if model.geom_bodyid[gid] == 0 and int(model.geom_type[gid]) == 6:
            rows.append((float(model.geom_pos[gid][0]), gid))
    rows.sort()
    return [gid for _, gid in rows]


def substep_contacts(model, data, feet, first_gid, step_top, riser_x):
    """Return dict foot -> (tread_force, riser_force) for the first step."""
    out = {}
    for i in range(data.ncon):
        c = data.contact[i]
        g1, g2 = int(c.geom1), int(c.geom2)
        if g1 in feet:
            foot, other = feet[g1], g2
        elif g2 in feet:
            foot, other = feet[g2], g1
        else:
            continue
        if other != first_gid:
            continue
        f = float(abs(data.efc_force[c.efc_address])) if c.efc_address >= 0 else 0.0
        if f < FORCE_MIN:
            continue
        n = np.asarray(c.frame, float)[:3]  # row-major: first three = normal
        pos = np.asarray(c.pos, float)
        tread_f, riser_f = out.get(foot, (0.0, 0.0))
        if abs(n[2]) > 0.5 and abs(pos[2] - step_top) < 0.05:
            tread_f = max(tread_f, f)
        elif abs(n[2]) < 0.6 and abs(n[0]) > 0.6 and abs(pos[0] - riser_x) < 0.05:
            riser_f = max(riser_f, f)
        out[foot] = (tread_f, riser_f)
    return out


def yaw_of(data):
    R = quat_to_matrix(np.asarray(data.qpos[3:7]))
    return float(np.arctan2(R[1, 0], R[0, 0]))


def run_case(rise, start_x, width, cmd, steps, substeps_per_tick=4):
    model, data = compile_scene("stairs", SceneParams(stair_rise=rise, stair_width=width))
    reset_for_policy(model, data, xy=(start_x, 0.0))
    ctrl = PolicyController(model, data)
    feet = foot_map(model)
    geoms = step_geoms(model)
    first_gid = geoms[0] if geoms else -1
    step_top, riser_x = float(rise), 1.5
    dt = float(model.opt.timestep)

    # initial penetration against the first step specifically
    initial_step_dist = None
    for i in range(data.ncon):
        c = data.contact[i]
        if first_gid in (int(c.geom1), int(c.geom2)):
            initial_step_dist = float(c.dist) if initial_step_dist is None else min(initial_step_dist, float(c.dist))

    tread_force = {}
    riser_force = {}
    first_tread_tick = None
    first_tread_body_x = None
    crossed_first = False
    max_abs_y_before_cross = abs(float(data.qpos[1]))
    min_z_before_cross = float(data.qpos[2])
    max_abs_y_global = abs(float(data.qpos[1]))
    min_z_global = float(data.qpos[2])
    max_x = float(data.qpos[0])
    trajectory = []

    for tick in range(steps):
        yaw = yaw_of(data)
        wz = float(np.clip(-2.0 * yaw, -0.9, 0.9))
        ctrl.command = np.array([cmd, 0.0, wz], float)
        action = ctrl.policy_action()
        for sub in range(substeps_per_tick):
            data.ctrl[:] = ctrl.pd_torque(action)
            mujoco.mj_step(model, data)
            x = float(data.qpos[0])
            y = float(data.qpos[1])
            z = float(data.qpos[2])
            max_abs_y_global = max(max_abs_y_global, abs(y))
            min_z_global = min(min_z_global, z)
            max_x = max(max_x, x)
            contacts = substep_contacts(model, data, feet, first_gid, step_top, riser_x)
            any_tread = False
            for foot, (tf, rf) in contacts.items():
                if tf > 0:
                    tread_force[foot] = max(tread_force.get(foot, 0.0), tf)
                    any_tread = True
                if rf > 0:
                    riser_force[foot] = max(riser_force.get(foot, 0.0), rf)
            if any_tread and first_tread_tick is None:
                first_tread_tick = tick
                first_tread_body_x = x
            if not crossed_first:
                max_abs_y_before_cross = max(max_abs_y_before_cross, abs(y))
                min_z_before_cross = min(min_z_before_cross, z)
                # crossing = body advanced past the first tread while it has
                # already loaded that tread; not merely the first contact.
                if first_tread_tick is not None and x > 1.8:
                    crossed_first = True
            if sub == 0 and tick % 10 == 0:
                trajectory.append({
                    "tick": tick,
                    "x": round(x, 3), "y": round(y, 3), "z": round(z, 3),
                    "yaw_deg": round(np.degrees(yaw), 1),
                })

    final_yaw = np.degrees(yaw_of(data))
    front_rear = bool(
        any(f.startswith("F") for f in tread_force) and any(f.startswith("R") for f in tread_force)
    )
    return {
        "rise_m": rise,
        "start_x": start_x,
        "width": width,
        "cmd": cmd,
        "steps": steps,
        "dt": dt,
        "initial_first_step_contact_dist": initial_step_dist,
        "first_tread_tick": first_tread_tick,
        "first_tread_body_x": round(first_tread_body_x, 3) if first_tread_body_x is not None else None,
        "tread_feet_with_force": {k: round(v, 1) for k, v in sorted(tread_force.items())},
        "riser_feet_with_force": {k: round(v, 1) for k, v in sorted(riser_force.items())},
        "front_and_rear_tread": front_rear,
        "crossed_first_step": crossed_first,
        "max_abs_y_before_cross": round(max_abs_y_before_cross, 3),
        "min_z_before_cross": round(min_z_before_cross, 3),
        "side_exit_before_cross": bool(max_abs_y_before_cross > width / 2.0),
        "fell_before_cross": bool(min_z_before_cross < 0.20),
        "max_abs_y_global": round(max_abs_y_global, 3),
        "min_z_global": round(min_z_global, 3),
        "fell_global": bool(min_z_global < 0.20),
        "max_x": round(max_x, 3),
        "final": {
            "x": round(float(data.qpos[0]), 3),
            "y": round(float(data.qpos[1]), 3),
            "z": round(float(data.qpos[2]), 3),
            "yaw_deg": round(final_yaw, 1),
        },
        "trajectory": trajectory,
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--rises", type=float, nargs="+", default=[0.05, 0.10, 0.15])
    ap.add_argument("--starts", type=float, nargs="+", default=[0.0, 1.2])
    ap.add_argument("--width", type=float, default=2.4)
    ap.add_argument("--cmd", type=float, default=0.8)
    ap.add_argument("--steps", type=int, default=500)
    ap.add_argument("--output", type=Path, required=True)
    args = ap.parse_args()
    if args.output.exists():
        ap.error("--output must name a new file")

    results = []
    for rise in args.rises:
        for start in args.starts:
            print(f"run rise={rise} start={start}", flush=True)
            results.append(run_case(rise, start, args.width, args.cmd, args.steps))

    payload = {"cases": results}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(payload, stream, indent=1)
    print(json.dumps([
        {
            "rise": r["rise_m"], "start": r["start_x"],
            "tread": r["tread_feet_with_force"],
            "front_rear": r["front_and_rear_tread"],
            "crossed": r["crossed_first_step"],
            "side_before_cross": r["side_exit_before_cross"],
            "fell_before_cross": r["fell_before_cross"],
        }
        for r in results
    ], ensure_ascii=False))


if __name__ == "__main__":
    main()
