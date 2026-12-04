"""Continue the measured competition climb and center all four feet on the platform.

This is a diagnostic entry. It restores `platform_arrival.json` (right-foot-first
competition climb with the 20 mm platform-rise limit) and replants each foot in
small, configurable steps. The output is a new arrival checkpoint that can be
fed to `audit_competition_platform_turn` without `--staged-center`.

Run from the repository root:
    python -m terrain_nav.diagnostics.competition.audit_competition_platform_center \
        terrain_nav/runs/competition_baseline/platform_rise20_v3/platform_arrival.json \
        terrain_nav/runs/competition_baseline/platform_rise20_v3/centered_arrival.json \
        --rounds 5 --step-length .08 --backshift
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from terrain_nav.adapters.sim_mujoco.scenarios import CompetitionParams, SceneParams, compile_scene
from terrain_nav.diagnostics.competition.audit_stair_roundtrip_phase1 import (
    foot_contacts,
    stair_platform_boxes,
    terrain,
)
from terrain_nav.diagnostics.competition.audit_stair_second_tread import continue_step


def _load_state(path: Path):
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


def _foot_snapshot(model, data, feet, platform):
    margins = platform.size[:2] - np.abs(data.geom_xpos[feet, :2] - platform.pos[:2])
    clearance = margins - model.geom_size[feet, 0, None]
    return {
        "base_xyz_m": data.qpos[:3].tolist(),
        "feet_xyz_m": data.geom_xpos[feet].tolist(),
        "min_foot_clearance_m": float(clearance.min()),
        "per_foot_clearance_m": clearance.min(axis=1).tolist(),
    }


def center(saved, model, data, rounds, step_length, backshift, preserve_yaw=True, max_stages=None,
           feet_order=(0, 1, 2, 3), landing_probe=False, front_x=None, rear_x=None,
           front_y=.16, rear_y_left=.16, rear_y_right=-.16, targets_xy=None, swing_lift=.035,
           deep_drop=False, observe_frame=None):
    feet, floor, boxes, _ = terrain(model, data)
    if saved["scene"] in ("competition_wood", "competition_arena", "competition_course"):
        boxes = stair_platform_boxes(model, boxes)
    platform = model.geom("competition_platform")
    if saved["surfaces"] != [platform.id] * 4:
        raise ValueError("center requires a four-foot platform arrival")

    state = {"model": model, "data": data, "feet": feet, "ground": floor,
             "first": platform.id, "pitch": saved["pitch"]}
    stages = []

    def observe(active_model, active_data, row):
        row["contacts"] = foot_contacts(active_model, active_data, feet, boxes, floor)
        margins = platform.size[:2] - np.abs(
            active_data.geom_xpos[feet, :2] - platform.pos[:2]
        )
        row["min_foot_clearance_m"] = float(
            (margins - active_model.geom_size[feet, 0, None]).min()
        )
        if observe_frame is not None:
            observe_frame(active_model, active_data, row)

    order = tuple(feet_order) * rounds
    for round_index, moving in enumerate(order):
        if max_stages is not None and len(stages) >= max_stages:
            return stages, None
        start = _foot_snapshot(model, data, feet, platform)
        if targets_xy is not None:
            target_x = float(targets_xy[moving, 0])
            target_y = float(targets_xy[moving, 1])
        else:
            target_cap = front_x if moving < 2 else rear_x
            target_x = target_cap if target_cap is not None else platform.pos[0] - (.04 if moving < 2 else .24)
            if moving < 2:
                target_y = front_y if moving == 0 else -front_y
            elif moving == 2:
                target_y = rear_y_left
            else:
                target_y = rear_y_right
        if step_length is not None:
            target_x = min(target_x, data.geom_xpos[feet[moving], 0] + step_length)
        result = continue_step(
            state, [platform.id] * 4, moving, platform.id, observe, landing_probe,
            f"center_round_{round_index}_foot_{moving}",
            target_x=target_x, include_current_height=True,
            extra_heights=((-0.20, -0.18, -0.16, -0.14, -0.12, -0.10, -0.08, -0.06, -0.04, -0.02)
                           if deep_drop else (-.10, -.08, -.06, -.04, -.02)),
            target_y_offset=target_y - data.geom_xpos[feet[moving], 1],
            prefer_torque_margin=True, backshift=backshift,
            preserve_measured_yaw=preserve_yaw, swing_lift=swing_lift,
        )
        end = _foot_snapshot(model, data, feet, platform)
        following = result.get("following_stage") or {}
        stages.append({
            "round": round_index,
            "foot": int(moving),
            "target_x_m": float(target_x),
            "target_y_m": float(target_y),
            "start": start,
            "end": end,
            "landing_stable": bool(following.get("landing_stable")),
            "abort": (following.get("abort") or {}).get("reason"),
            "result": result,
        })
        if not following.get("landing_stable"):
            return stages, f"center_failed_foot_{moving}"
        if max_stages is not None and len(stages) >= max_stages:
            return stages, None
    return stages, None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("arrival", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--rounds", type=int, default=4)
    parser.add_argument("--step-length", type=float, default=.08)
    parser.add_argument("--backshift", action="store_true")
    parser.add_argument("--no-preserve-yaw", action="store_true")
    parser.add_argument("--stages", type=int, default=None,
                        help="stop after this many successful foot replants")
    parser.add_argument("--feet", type=int, nargs="+", default=None,
                        help="foot order (0=FL, 1=FR, 2=RL, 3=RR)")
    parser.add_argument("--landing-probe", action="store_true",
                        help="apply the bounded 6 mm downward probe in the hold")
    parser.add_argument("--front-x", type=float, default=None)
    parser.add_argument("--rear-x", type=float, default=None)
    parser.add_argument("--front-y", type=float, default=.16)
    parser.add_argument("--rear-y-left", type=float, default=.16)
    parser.add_argument("--rear-y-right", type=float, default=-.16)
    parser.add_argument("--target-arrival", type=Path,
                        help="use the per-foot XY of this saved arrival as targets")
    parser.add_argument("--swing-lift", type=float, default=.035)
    parser.add_argument("--deep-drop", action="store_true",
                        help="search base heights down to -0.20 m")
    args = parser.parse_args()

    saved, model, data = _load_state(args.arrival)
    targets_xy = None
    if args.target_arrival is not None:
        target_saved, target_model, target_data = _load_state(args.target_arrival)
        target_feet, _, _, _ = terrain(target_model, target_data)
        targets_xy = target_data.geom_xpos[target_feet, :2].copy()
    stages, abort = center(saved, model, data, args.rounds, args.step_length, args.backshift,
                           preserve_yaw=not args.no_preserve_yaw, max_stages=args.stages,
                           feet_order=tuple(args.feet) if args.feet else (0, 1, 2, 3),
                           landing_probe=args.landing_probe,
                           front_x=args.front_x, rear_x=args.rear_x,
                           front_y=args.front_y, rear_y_left=args.rear_y_left,
                           rear_y_right=args.rear_y_right, targets_xy=targets_xy,
                           swing_lift=args.swing_lift, deep_drop=args.deep_drop)
    feet, _, _, _ = terrain(model, data)
    platform = model.geom("competition_platform")
    final = _foot_snapshot(model, data, feet, platform)
    summary = {"start_time_s": saved["time_s"], "rounds": args.rounds,
               "step_length_m": args.step_length, "backshift": args.backshift,
               "abort": abort, "stages": stages, "final": final}
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(summary, stream, allow_nan=False)
    print("abort", abort, flush=True)
    print("final", json.dumps(final, ensure_ascii=False), flush=True)

    if abort is None:
        state = np.empty(mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_INTEGRATION))
        mujoco.mj_getState(model, data, state, mujoco.mjtState.mjSTATE_INTEGRATION)
        checkpoint = {"scene": saved["scene"], "mujoco_version": mujoco.__version__,
                      "pitch": saved["pitch"], "surfaces": [int(platform.id)] * 4,
                      "state": state.tolist(), "time_s": float(data.time)}
        centered = args.output.with_name(args.output.stem + "_arrival.json")
        with centered.open("x", encoding="utf-8") as stream:
            json.dump(checkpoint, stream, allow_nan=False)
        print("centered_arrival", centered, flush=True)


if __name__ == "__main__":
    main()
