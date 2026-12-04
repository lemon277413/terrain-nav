"""Run the right-leading competition climb and retain exact turn handoffs."""

import argparse
import json
from dataclasses import asdict
from pathlib import Path

import mujoco
import numpy as np

from terrain_nav.adapters.sim_mujoco.scenarios import CompetitionParams

from terrain_nav.diagnostics.competition.audit_stair_roundtrip_phase1 import first_descent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--rise-limit", type=float, default=.02)
    parser.add_argument("--scene", default="competition_stairs")
    parser.add_argument("--start-y", type=float, default=0.)
    parser.add_argument("--all-level-offsets", action="store_true")
    parser.add_argument("--left-rear-offset", type=float, default=.05)
    parser.add_argument("--final-rear-offset", type=float, default=.03)
    parser.add_argument("--final-centered", action="store_true")
    parser.add_argument("--start-yaw-deg", type=float, default=0.)
    parser.add_argument("--old-climb", action="store_true")
    parser.add_argument("--lead-foot", type=int, choices=(0, 1), default=1)
    parser.add_argument("--start-x-offset", type=float, default=0.)
    parser.add_argument("--stair-tread", type=float, default=None)
    args = parser.parse_args()
    competition = CompetitionParams(stair_tread=args.stair_tread) if args.stair_tread else None
    if args.old_climb:
        args.left_rear_offset = .05
        args.final_rear_offset = 0.
        args.final_centered = False
    args.output.mkdir(parents=True, exist_ok=False)

    def checkpoint(label, state, surfaces):
        model, data = state["model"], state["data"]
        spec = mujoco.mjtState.mjSTATE_INTEGRATION
        vector = np.empty(mujoco.mj_stateSize(model, spec))
        mujoco.mj_getState(model, data, vector, spec)
        with (args.output / f"{label}.json").open("x", encoding="utf-8") as stream:
            json.dump({"scene": args.scene, "mujoco_version": mujoco.__version__,
                       "pitch": state["pitch"], "surfaces": list(map(int, surfaces)),
                       "state": vector.tolist(), "time_s": float(data.time),
                       "competition": asdict(competition) if competition is not None else None}, stream)
        print(label, data.time, flush=True)

    run = first_descent(True, args.lead_foot, args.start_y, chain=True, rear_prestep=True, up_entry=True, transfer=True,
                        ascent_levels=4, ascent_lower_shift=True, ascent_torque_margin=True,
                        ascent_rear_offset=.05, ascent_backshift=True, competition_entry=True,
                        competition_scene=args.scene,
                        lift_transfer=True, left_rear_offset=args.left_rear_offset, competition_yaw=True,
                        ascent_all_level_offsets=args.all_level_offsets,
                        final_rear_offset=args.final_rear_offset,
                        final_centered=args.final_centered,
                        start_yaw=np.deg2rad(args.start_yaw_deg),
                        start_x_offset=args.start_x_offset,
                        competition_params=competition,
                        measured_yaw_all=bool(args.start_yaw_deg),
                        stage13_measured_yaw=not args.old_climb,
                        final_platform_measured_yaw=not args.old_climb,
                        platform_rise_limit=args.rise_limit, checkpoint=checkpoint)
    with (args.output / "climb.json").open("x", encoding="utf-8") as stream:
        json.dump(run, stream, allow_nan=False)
    for i, stage in enumerate(run.get("steps", []), 1):
        following = stage.get("following_stage") or {}
        print(i, stage.get("foot"), following.get("landing_stable"),
              (following.get("abort") or {}).get("reason"), flush=True)


if __name__ == "__main__":
    main()
