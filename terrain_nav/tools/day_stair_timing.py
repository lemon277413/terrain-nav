"""D2: per-foot, per-physics-substep stair timing, with configurable tread.

Records the first time each foot loads the first tread (normal force > 1 N),
the first riser contact, the first body crossing (x > 1.8), the first side exit
and the first fall, then decides the positive control only on the pre-crossing
window. Adds 0.10/0.20 and 0.15/0.30 staircases (both ratio 0.5).

Read-only; no production code is modified.

Run:
    python -m terrain_nav.tools.day_stair_timing --output <followup>/d2_timing.json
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

FORCE_MIN = 1.0


def foot_map(model):
    out = {}
    for gid in range(model.ngeom):
        body = model.body(model.geom_bodyid[gid]).name
        if "calf" in body:
            side = "L" if "left" in body else "R"
            end = "F" if "front" in body else "R"
            out[gid] = f"{end}{side}"
    return out


def first_step(model):
    rows = []
    for gid in range(model.ngeom):
        if model.geom_bodyid[gid] == 0 and int(model.geom_type[gid]) == 6:
            rows.append((float(model.geom_pos[gid][0]), gid))
    rows.sort()
    return rows[0][1] if rows else -1


def yaw_of(data):
    R = quat_to_matrix(np.asarray(data.qpos[3:7]))
    return float(np.arctan2(R[1, 0], R[0, 0]))


def contacts(model, data, feet, first_gid, top, riser_x, force_min, tread_nz):
    """foot -> {"tread": (force, pos, normal) | None, "riser": ...}."""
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
        if f < force_min:
            continue
        n = np.asarray(c.frame, float)[:3]
        pos = np.asarray(c.pos, float)
        entry = out.setdefault(foot, {"tread": None, "riser": None})
        if abs(n[2]) >= tread_nz and abs(pos[2] - top) < 0.05:
            if entry["tread"] is None or f > entry["tread"][0]:
                entry["tread"] = (f, pos, n)
        elif abs(n[2]) < 0.6 and abs(n[0]) > 0.6 and abs(pos[0] - riser_x) < 0.05:
            if entry["riser"] is None or f > entry["riser"][0]:
                entry["riser"] = (f, pos, n)
    return out


def run_case(rise, tread, start_x, width, cmd, steps, force_min, tread_nz):
    model, data = compile_scene("stairs", SceneParams(stair_rise=rise, stair_tread=tread, stair_width=width))
    reset_for_policy(model, data, xy=(start_x, 0.0))
    ctrl = PolicyController(model, data)
    feet = foot_map(model)
    gid = first_step(model)
    top, riser_x = float(rise), 1.5
    dt = float(model.opt.timestep)
    sub_dt = dt

    events = {}
    loads = {}

    def mark(name, tick, sub, x, y, z, contact=None):
        if name not in events:
            events[name] = {
                "tick": int(tick), "t_s": round(tick * 4 * sub_dt + sub * sub_dt, 3),
                "body_x": round(x, 3), "body_y": round(y, 3), "body_z": round(z, 3),
                "contact": contact,
            }

    for tick in range(steps):
        yaw = yaw_of(data)
        wz = float(np.clip(-2.0 * yaw, -0.9, 0.9))
        ctrl.command = np.array([cmd, 0.0, wz], float)
        action = ctrl.policy_action()
        for sub in range(4):
            data.ctrl[:] = ctrl.pd_torque(action)
            mujoco.mj_step(model, data)
            x, y, z = float(data.qpos[0]), float(data.qpos[1]), float(data.qpos[2])
            cs = contacts(model, data, feet, gid, top, riser_x, force_min, tread_nz)
            for foot, entry in cs.items():
                tread_hit = entry.get("tread")
                if tread_hit:
                    f, pos, n = tread_hit
                    loads[foot] = max(loads.get(foot, 0.0), f)
                    detail = {"foot": foot, "force": round(f, 1),
                              "pos": [round(float(v), 3) for v in pos],
                              "normal": [round(float(v), 3) for v in n]}
                    if foot.startswith("F"):
                        mark("first_front_tread", tick, sub, x, y, z, detail)
                    else:
                        mark("first_rear_tread", tick, sub, x, y, z, detail)
                    mark("first_tread", tick, sub, x, y, z, detail)
                riser_hit = entry.get("riser")
                if riser_hit:
                    f, pos, n = riser_hit
                    mark("first_riser", tick, sub, x, y, z,
                         {"foot": foot, "force": round(f, 1),
                          "pos": [round(float(v), 3) for v in pos],
                          "normal": [round(float(v), 3) for v in n]})
            if x > 1.8:
                mark("crossed_x1p8", tick, sub, x, y, z)
            if abs(y) > width / 2.0:
                mark("side_exit", tick, sub, x, y, z)
            if z < 0.20:
                mark("fall", tick, sub, x, y, z)

    t = {k: v["t_s"] for k, v in events.items()}
    cross = t.get("crossed_x1p8")
    front = t.get("first_front_tread")
    rear = t.get("first_rear_tread")
    side = t.get("side_exit")
    fall = t.get("fall")

    def before(a, b):
        return a is not None and (b is None or a < b)

    positive = bool(
        front is not None and rear is not None
        and (cross is None or (front < cross and rear < cross))
        and before(front, side) and before(rear, side)
        and before(front, fall) and before(rear, fall)
        and cross is not None
        and (side is None or cross < side)
        and (fall is None or cross < fall)
    )
    return {
        "rise": rise, "tread": tread, "ratio": round(rise / tread, 3),
        "start_x": start_x, "width": width, "cmd": cmd,
        "events": events,
        "tread_loads": {k: round(v, 1) for k, v in sorted(loads.items())},
        "positive_control": positive,
        "first_tread_body_x": events.get("first_tread", {}).get("body_x"),
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--cases", type=str, nargs="+",
                    default=["0.05:0.30", "0.10:0.30", "0.15:0.30", "0.10:0.20"])
    ap.add_argument("--starts", type=float, nargs="+", default=[0.0, 1.2])
    ap.add_argument("--width", type=float, default=2.4)
    ap.add_argument("--cmd", type=float, default=0.8)
    ap.add_argument("--steps", type=int, default=500)
    ap.add_argument("--force-min", type=float, default=FORCE_MIN)
    ap.add_argument("--tread-nz", type=float, default=0.5, help="min |n_z| for a tread contact")
    ap.add_argument("--output", type=Path, required=True)
    args = ap.parse_args()
    if args.output.exists():
        ap.error("--output must name a new file")

    results = []
    for spec in args.cases:
        rise, tread = (float(v) for v in spec.split(":"))
        for start in args.starts:
            print(f"case {rise}/{tread} start={start}", flush=True)
            results.append(run_case(rise, tread, start, args.width, args.cmd, args.steps,
                                    args.force_min, args.tread_nz))

    payload = {"cases": results}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(payload, stream, indent=1)
    print(json.dumps([
        {"rise": r["rise"], "tread": r["tread"], "start": r["start_x"],
         "positive": r["positive_control"], "events": sorted(r["events"].keys())}
        for r in results
    ], ensure_ascii=False))


if __name__ == "__main__":
    main()
