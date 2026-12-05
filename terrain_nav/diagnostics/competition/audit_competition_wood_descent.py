"""Descend the competition_wood compound ramp from a platform-turn checkpoint.

The checkpoint is the final state of `audit_competition_platform_turn` after the
90-degree turn (scene `competition_wood`, four feet on the platform, heading -Y).
The script holds the heading, commands a constant forward speed, and records
terrain contacts, body height, tilt and lateral drift until the ramp exit.

Run:
    python -m terrain_nav.diagnostics.competition.audit_competition_wood_descent \
        .../wood_turn_arrival.json .../wood_descent.json --speed .45
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from terrain_nav.adapters.sim_mujoco.controller import PolicyController
from terrain_nav.adapters.sim_mujoco.scenarios import CompetitionParams, SceneParams, compile_scene
from terrain_nav.sim.run_sim import robot_pose


def load(path: Path):
    saved = json.loads(path.read_text(encoding="utf-8"))
    params = (SceneParams(competition=CompetitionParams(**saved["competition"]))
              if saved.get("competition") else None)
    model, data = compile_scene(saved["scene"], params)
    state = np.asarray(saved["state"], float)
    mujoco.mj_setState(model, data, state, mujoco.mjtState.mjSTATE_INTEGRATION)
    restored = np.empty_like(state)
    mujoco.mj_getState(model, data, restored, mujoco.mjtState.mjSTATE_INTEGRATION)
    np.testing.assert_array_equal(restored, state)
    mujoco.mj_forward(model, data)
    return saved, model, data


def contacts(model, data):
    force = np.zeros(6)
    out = []
    for i, contact in enumerate(data.contact[:data.ncon]):
        a, b = map(int, contact.geom)
        if model.geom_bodyid[a] == 0 == model.geom_bodyid[b]:
            continue
        if model.geom_bodyid[a] == 0:
            world, robot = a, b
        elif model.geom_bodyid[b] == 0:
            world, robot = b, a
        else:
            continue
        mujoco.mj_contactForce(model, data, i, force)
        if force[0] <= 1.:
            continue
        out.append({"terrain": model.geom(world).name,
                    "robot": model.body(int(model.geom_bodyid[robot])).name,
                    "force_n": float(force[0]),
                    "normal_z": float(contact.frame[2])})
    return out


def descend(saved, model, data, speed=.45, steps=500, target_y=-2.55, hold_ticks=25,
            lateral_target=2.75, lateral_gain=1.5, observe_frame=None):
    if saved["scene"] not in ("competition_wood", "competition_course", "competition_arena"):
        raise ValueError(f"expected a wood-layout scene, got {saved['scene']}")
    ctrl = PolicyController(model, data)
    target_yaw = -np.pi / 2
    rows = []
    arrival = None
    abort = None
    for tick in range(steps):
        x, y, yaw = robot_pose(data)
        yaw_error = (target_yaw - yaw + np.pi) % (2 * np.pi) - np.pi
        if arrival is None and y <= target_y:
            arrival = tick
        done = arrival is not None and tick >= arrival + hold_ticks
        vx = 0. if arrival is not None else speed
        wz = 0. if done else float(np.clip(2. * yaw_error, -.5, .5))
        vy = 0. if arrival is not None else float(np.clip(
            lateral_gain * (lateral_target - x), -.2, .2))
        ctrl.set_command(vx, vy, wz)
        current = contacts(model, data)
        speed_now = float(np.linalg.norm(data.qvel[:3]))
        rows.append({"tick": tick, "time_s": float(data.time), "pose": [float(x), float(y), float(yaw)],
                     "body_z": float(data.qpos[2]), "speed_mps": speed_now,
                     "tilt_deg": ctrl.tilt_deg(), "command": ctrl.command.tolist(),
                     "phase": "ramp_descent" if arrival is None else "exit_hold",
                     "contacts": current})
        if observe_frame is not None:
            observe_frame(model, data, rows[-1])
        if ctrl.tilt_deg() > 35. or data.qpos[2] < .20:
            abort = "tilt_or_body_height"
            break
        if done:
            break
        ctrl.step()
    tail = rows[-13:]
    final = rows[-1]
    passed = (abort is None and arrival is not None and final["pose"][1] <= target_y + .05
              and final["body_z"] < .50 and abs(final["pose"][0] - lateral_target) < .45
              and len(tail) == 13 and all(r["tilt_deg"] < 35. and r["speed_mps"] < .05 for r in tail))
    return {"scene": saved["scene"], "speed": speed, "passed": passed,
            "abort": abort, "arrival_tick": arrival, "rows": rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("arrival", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--speed", type=float, default=.45)
    parser.add_argument("--steps", type=int, default=500)
    parser.add_argument("--target-y", type=float, default=-2.55)
    parser.add_argument("--hold-ticks", type=int, default=25)
    parser.add_argument("--lateral-target", type=float, default=2.75)
    parser.add_argument("--lateral-gain", type=float, default=1.5)
    args = parser.parse_args()

    saved, model, data = load(args.arrival)
    result = descend(saved, model, data, speed=args.speed, steps=args.steps, target_y=args.target_y,
                     hold_ticks=args.hold_ticks, lateral_target=args.lateral_target,
                     lateral_gain=args.lateral_gain)
    final = result["rows"][-1]
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, allow_nan=False)
    print("passed", result["passed"], "abort", result["abort"], "arrival", result["arrival_tick"],
          "final", [round(v, 3) for v in final["pose"]],
          "z", round(final["body_z"], 3), "tilt", round(final["tilt_deg"], 2), flush=True)


if __name__ == "__main__":
    main()
