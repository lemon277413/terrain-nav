"""Paired stock-policy baselines on the provisional competition geometry."""

from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import asdict, dataclass
from hashlib import sha256
import json
from pathlib import Path

import mujoco
import numpy as np

from terrain_nav.adapters.sim_mujoco.competition import CompetitionParams
from terrain_nav.adapters.sim_mujoco.controller import PolicyController, policy_path, reset_for_policy
from terrain_nav.adapters.sim_mujoco.scenarios import compile_scene
from terrain_nav.sim.run_sim import robot_pose, run


@dataclass(frozen=True)
class Case:
    scene: str
    start_x: float
    goal_x: float
    top_z: float
    down: bool
    width: float


def cases():
    p = CompetitionParams()
    stairs_top = p.approach_x + (p.stair_count - 1) * p.stair_tread + p.platform_size[0] / 2
    ramp_top = p.approach_x + p.ramp_length + p.platform_size[1] / 2
    return {
        "stairs_up": Case("competition_stairs", 0., stairs_top, p.platform_height, False, p.stair_width),
        "stairs_down": Case("competition_stairs", stairs_top, .25, p.platform_height, True, p.stair_width),
        "ramp_up": Case("competition_ramp", 0., ramp_top, p.platform_height, False, p.ramp_width),
        "ramp_down": Case("competition_ramp", ramp_top, .25, p.platform_height, True, p.ramp_width),
    }


def baseline(case, steps, y, yaw_offset, nav_log, speed=None, hold_ticks=0, zero_yaw_at_hold=False):
    yaw = (np.pi if case.down else 0.) + np.deg2rad(yaw_offset)
    rows = []
    target = np.array([case.goal_x, 0.])

    def initialize(model, data):
        data.qpos[:2] = (case.start_x, y)
        data.qpos[2] += case.top_z if case.down else 0.
        data.qpos[3:7] = (np.cos(yaw / 2), 0., 0., np.sin(yaw / 2))
        mujoco.mj_forward(model, data)

    def observe(step, model, data, ctrl, out=None):
        pose = robot_pose(data)
        contacts = []
        force = np.zeros(6)
        for i, contact in enumerate(data.contact):
            a, b = map(int, contact.geom)
            if (model.geom_bodyid[a] == 0) == (model.geom_bodyid[b] == 0):
                continue
            ground, robot = (a, b) if model.geom_bodyid[a] == 0 else (b, a)
            mujoco.mj_contactForce(model, data, i, force)
            if force[0] > 1.:
                contacts.append({
                    "terrain": model.geom(ground).name, "robot": model.body(int(model.geom_bodyid[robot])).name,
                    "robot_geom": robot, "force_n": float(force[0]), "abs_normal_z": abs(float(contact.frame[2])),
                })
        tilt = ctrl.tilt_deg()
        rows.append({
            "tick": step, "seconds": float(data.time), "pose": pose.tolist(), "z": ctrl.base_height(),
            "tilt_deg": tilt, "velocity": data.qvel[:3].tolist(), "command": ctrl.command.tolist(),
            "contacts": contacts, "state": out.state.value if out else None, "reason": out.reason if out else None,
            "reached_xy": bool(np.linalg.norm(target - pose[:2]) < .25),
        })
        return tilt >= 40.

    arrival_tick = None
    if speed is None:
        run(case.scene, steps, goal=tuple(target), verbose=False, diagnostics_jsonl=nav_log,
            initialize=initialize, observe=observe)
    else:
        model, data = compile_scene(case.scene)
        reset_for_policy(model, data)
        initialize(model, data)
        ctrl = PolicyController(model, data)
        for tick in range(steps):
            heading = robot_pose(data)[2]
            yaw_error = (yaw - heading + np.pi) % (2 * np.pi) - np.pi
            turn = 0. if arrival_tick is not None and zero_yaw_at_hold else float(np.clip(2 * yaw_error, -.6, .6))
            ctrl.set_command(0. if tick < 4 or arrival_tick is not None else speed, 0.,
                             turn)
            if observe(tick, model, data, ctrl):
                break
            if rows[-1]["reached_xy"] and arrival_tick is None:
                arrival_tick = tick
            if arrival_tick is not None and tick >= arrival_tick + hold_ticks:
                break
            ctrl.step()
    last = rows[-1]
    riser_samples = sum(any(c["terrain"].startswith("stair_") and c["abs_normal_z"] < .5
                           for c in r["contacts"]) for r in rows)
    nominal_z = 0. if case.down else case.top_z
    outcome = {
        "ticks": len(rows), "final_pose": last["pose"], "final_z": last["z"],
        "max_abs_y_m": max(abs(r["pose"][1]) for r in rows),
        "max_tilt_deg": max(r["tilt_deg"] for r in rows),
        "riser_contact_samples": riser_samples, "first_forward_cmd": next(
            (r["tick"] for r in rows if r["command"][0] > .05), None),
        "reasons": dict(Counter(r["reason"] for r in rows if r["reason"])),
        "ground_or_platform_goal": (
            last["reached_xy"] and abs(last["z"] - nominal_z - .39) < .15
            and max(abs(r["pose"][1]) for r in rows) < case.width / 2 and last["tilt_deg"] < 40.
        ),
        "stable_hold": None if not hold_ticks else (
            arrival_tick is not None and last["tick"] >= arrival_tick + hold_ticks
            and all(r["reached_xy"] and r["tilt_deg"] < 40. and np.linalg.norm(r["velocity"]) < .05
                    for r in rows[-13:])
        ),
        "termination": "tilt" if last["tilt_deg"] >= 40. else ("xy_goal" if last["reached_xy"] else "time_limit"),
    }
    return outcome, rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="new output directory")
    parser.add_argument("--cases", nargs="+", choices=cases(), default=list(cases()))
    parser.add_argument("--mode", choices=("all", "control", "nav"), default="all")
    parser.add_argument("--steps", default=250, type=int)
    parser.add_argument("--offset", action="store_true", help="also test +30 mm lateral and +5 deg heading")
    parser.add_argument("--hold-ticks", default=0, type=int, help="zero forward for N ticks after arrival (control mode)")
    parser.add_argument("--zero-yaw-at-hold", action="store_true", help="also zero yaw rate after arrival")
    args = parser.parse_args()
    if args.steps <= 0:
        parser.error("--steps must be positive")
    if args.hold_ticks < 0 or (args.hold_ticks and args.mode != "control"):
        parser.error("--hold-ticks must be nonnegative and requires control mode")
    if args.zero_yaw_at_hold and not args.hold_ticks:
        parser.error("--zero-yaw-at-hold requires --hold-ticks")
    args.output.mkdir(parents=True, exist_ok=False)
    starts = ((0., 0.), (.03, 5.)) if args.offset else ((0., 0.),)
    controls = (.25, .45, .75, 1.)
    modes = (*controls, None) if args.mode == "all" else (controls if args.mode == "control" else (None,))
    with (args.output / "summary.jsonl").open("x", encoding="utf-8") as summary:
        weight = sha256(policy_path().read_bytes()).hexdigest()
        for name in args.cases:
            case = cases()[name]
            for start_index, (y, yaw) in enumerate(starts):
                for speed in modes:
                    label = f"{name}_{start_index}_{'nav' if speed is None else f'vx{speed:.2f}'}"
                    result, trace = baseline(case, args.steps, y, yaw, args.output / f"{label}_nav.jsonl",
                                             speed, args.hold_ticks, args.zero_yaw_at_hold)
                    record = {
                        "run_id": label, "dimensions": "provisional", "geometry": asdict(CompetitionParams()),
                        "case": asdict(case), "start_y": y, "yaw_offset_deg": yaw,
                        "speed": speed, "hold_ticks": args.hold_ticks, "zero_yaw_at_hold": args.zero_yaw_at_hold,
                        "policy_sha256": weight, "mujoco_version": mujoco.__version__,
                        **result,
                    }
                    (args.output / f"{label}.json").write_text(json.dumps(trace), encoding="utf-8")
                    print(json.dumps(record), file=summary, flush=True)
                    print(label, result["termination"], result["ground_or_platform_goal"],
                          result["final_pose"], result["riser_contact_samples"], flush=True)


if __name__ == "__main__":
    main()
