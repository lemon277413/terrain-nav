"""Run the whole competition course as one continuous simulation.

Stage order (one MuJoCo model, one initialization):

1. right-foot-first climb of the competition stairs (28 segments)
2. 10-round platform centering (40 foot replants)
3. stock-policy 90-degree turn on the platform
4. compound-ramp descent
5. stock-policy 90-degree turn at the ramp exit (facing -X)
6. flat walk through the arch along -X to the finish

Stages 1-4 are the validated wood chain; stages 5-6 use the stock walking
policy. The course scene (`competition_course`) places the arch after the ramp
with its tunnel parallel to the stair entry axis (+X), so the robot turns 90
degrees at the bottom of the ramp and walks -X through it.

Run from the repository root:
    python -m terrain_nav.tools.day_course_full --summary runs/course.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from terrain_nav.adapters.sim_mujoco.controller import PolicyController
from terrain_nav.adapters.sim_mujoco.scenarios import compile_scene
from terrain_nav.diagnostics.competition.audit_competition_platform_center import center
from terrain_nav.diagnostics.competition.audit_competition_platform_turn import (
    turn_from_state,
    turn_on_flat,
)
from terrain_nav.diagnostics.competition.audit_competition_wood_descent import descend
from terrain_nav.diagnostics.competition.audit_stair_roundtrip_phase1 import first_descent
from terrain_nav.sim.run_sim import robot_pose

SCENE = "competition_course"
ARCH_CENTER_Y = -3.05
ARCH_ENTRY_X = 2.60
ARCH_EXIT_X = 1.70
TARGET_YAW_WEST = -np.pi


def run_course(*, turn_rate=.65, descent_speed=.75, walk_speed=.45, hold_ticks=100,
               observe_frame=None, still_dir=None):
    model, data = compile_scene(SCENE)
    mujoco.mj_forward(model, data)
    captured = {}

    def checkpoint(label, state, surfaces):
        if label == "platform_arrival":
            captured.update(state=state, surfaces=[int(g) for g in surfaces],
                            time_s=float(state["data"].time))

    def chapter(title):
        if hasattr(observe_frame, "set_chapter"):
            observe_frame.set_chapter(title)

    def still(name):
        if still_dir is not None and hasattr(observe_frame, "save_still"):
            observe_frame.save_still(still_dir, name)

    summary = {"scene": SCENE, "turn_rate": turn_rate, "descent_speed": descent_speed,
               "walk_speed": walk_speed}

    chapter("① 右脚先迈连续登台")
    run = first_descent(
        True, 1, 0.0, chain=True, rear_prestep=True, up_entry=True, transfer=True,
        ascent_levels=4, ascent_lower_shift=True, ascent_torque_margin=True,
        ascent_rear_offset=.05, ascent_backshift=True, competition_entry=True,
        competition_scene=SCENE, lift_transfer=True, left_rear_offset=.05,
        competition_yaw=True, final_rear_offset=0., stage13_measured_yaw=False,
        final_platform_measured_yaw=False, platform_rise_limit=.02,
        checkpoint=checkpoint, observe_frame=observe_frame)
    if "state" not in captured:
        raise SystemExit("climb did not reach the platform")
    steps = run.get("steps", [])
    stable = sum(bool((s.get("following_stage") or {}).get("landing_stable")) for s in steps)
    summary["climb"] = {"segments": len(steps), "stable": stable,
                        "time_s": captured["time_s"],
                        "passed": bool(len(steps) == 28 and stable == 28)}
    if not summary["climb"]["passed"]:
        raise SystemExit(f"climb did not reproduce 28/28: {len(steps)}/{stable}")

    state = captured["state"]
    model, data = state["model"], state["data"]
    saved = {"scene": SCENE, "pitch": state["pitch"], "surfaces": captured["surfaces"],
             "time_s": captured["time_s"], "competition": None}

    still("1_platform_arrival")

    chapter("② 平台居中")
    stages, abort = center(saved, model, data, 10, .04, True, landing_probe=True,
                           front_x=2.76, rear_x=2.59, observe_frame=observe_frame)
    summary["center"] = {"stages": len(stages),
                         "stable": sum(bool(s["landing_stable"]) for s in stages),
                         "abort": abort, "time_s": float(data.time)}
    if abort is not None:
        raise SystemExit(f"centering failed: {abort}")
    still("2_centered")

    chapter("③ 平台 90° 转向")
    turn_result = turn_from_state(saved, model, data, turn_rate, turn_stop_error=.02,
                                  hold_feedback=True, observe_frame=observe_frame)
    summary["turn"] = {"passed": bool(turn_result["passed"]), "abort": turn_result["abort"],
                       "yaw_error_deg": (float(abs(turn_result["rows"][-1]["pose"][2] + np.pi / 2)
                                               * 180. / np.pi) if turn_result["rows"] else None),
                       "time_s": float(data.time)}
    if not turn_result["passed"]:
        raise SystemExit(f"turn failed: {turn_result['abort']}")
    still("3_turned")

    chapter("④ 复合坡道下行")
    # The 0.75 m/s descent coasts ~0.2-0.35 m after the arrival trigger, so
    # stop short of the tunnel centreline. Keep x at 2.80: at 2.75 the right
    # feet (x-0.16 = 2.59) graze the arch's north wall end at x=2.60.
    descent = descend(saved, model, data, speed=descent_speed, hold_ticks=hold_ticks,
                      target_y=-2.80, lateral_target=2.80, observe_frame=observe_frame)
    final = descent["rows"][-1]
    summary["descent"] = {"passed": bool(descent["passed"]), "abort": descent["abort"],
                          "final_pose": final["pose"], "body_z_m": final["body_z"],
                          "time_s": float(data.time)}
    if not descent["passed"]:
        raise SystemExit(f"descent failed: {descent['abort']} final={final['pose']} "
                         f"z={final['body_z']} speed={final['speed_mps']}")
    aligned = bool(final["pose"][0] >= 2.77 and -3.14 <= final["pose"][1] <= -2.92)
    summary["descent"]["aligned"] = aligned
    if not aligned:
        raise SystemExit(f"descent exit not aligned with the tunnel: {final['pose'][:2]}")
    still("4_descent_end")

    chapter("⑤ 坡底右转 90°")
    flat_turn = turn_on_flat(model, data, TARGET_YAW_WEST, turn_rate=turn_rate,
                             stop_error=.02, observe_frame=observe_frame)
    summary["flat_turn"] = {"passed": bool(flat_turn["passed"]), "abort": flat_turn["abort"],
                            "yaw_error_deg": flat_turn["yaw_error_deg"],
                            "time_s": float(data.time)}
    turn_tail = flat_turn["rows"][-1]
    summary["flat_turn"].update(final_pose=turn_tail["pose"], body_z_m=float(data.qpos[2]),
                                feet_loaded=bool(all(turn_tail["contacts_loaded"])))
    if not flat_turn["passed"]:
        raise SystemExit(f"flat turn failed: {flat_turn['abort']}")
    still("5_turned_flat")

    # --- X tunnel: stock policy walks -X through the arch ------------------ #
    chapter("⑥ 穿拱洞（沿 −X）")
    wall_ids = {i for i in range(model.ngeom) if model.geom(i).name.startswith("arch_wall")}
    controller = PolicyController(model, data)
    inside, wall_contacts, min_z = [], set(), 1.0
    exit_x = None
    ticks = 0
    for ticks in range(500):
        yaw = float(robot_pose(data)[2])
        heading_error = float((TARGET_YAW_WEST - yaw + np.pi) % (2 * np.pi) - np.pi)
        controller.set_command(walk_speed, 0., float(np.clip(2. * heading_error, -.3, .3)))
        controller.step()
        pose = robot_pose(data)
        min_z = min(min_z, float(data.qpos[2]))
        for contact in data.contact[:data.ncon]:
            a, b = int(contact.geom[0]), int(contact.geom[1])
            if a in wall_ids or b in wall_ids:
                wall_contacts.add(a if a in wall_ids else b)
        if observe_frame is not None:
            observe_frame(model, data, {"time_s": float(data.time), "phase": "arch_walk",
                                        "pose": [float(v) for v in pose]})
        if ARCH_EXIT_X <= pose[0] <= ARCH_ENTRY_X:
            inside.append((float(pose[0]), float(pose[1])))
        if pose[0] < ARCH_EXIT_X - 0.05 and exit_x is None:
            exit_x = float(pose[0])
        if pose[0] <= 1.25:
            break
        if data.qpos[2] < 0.20:
            break
    for _ in range(50):
        controller.set_command(0., 0., 0.)
        controller.step()
        if observe_frame is not None:
            observe_frame(model, data, {"time_s": float(data.time), "phase": "exit_hold",
                                        "pose": [float(v) for v in robot_pose(data)]})
    final_pose = robot_pose(data)
    lateral = max((abs(y - ARCH_CENTER_Y) for _, y in inside), default=None)
    summary["arch"] = {
        "ticks": ticks + 1,
        "inside_frames": len(inside),
        "max_lateral_offset_m": lateral,
        "exit_x_m": exit_x,
        "final_pose": [float(v) for v in final_pose],
        "min_body_z_m": min_z,
        "wall_contacts": sorted(int(i) for i in wall_contacts),
        "time_s": float(data.time),
        "passed": bool(len(inside) > 20 and exit_x is not None and lateral is not None
                       and lateral <= 0.20 and not wall_contacts and min_z > 0.30
                       and final_pose[0] <= 1.35),
    }
    still("6_arch_exit")
    summary["passed"] = all(summary[k]["passed"] for k in
                            ("climb", "turn", "flat_turn", "descent", "arch"))
    summary["center_ok"] = abort is None
    return summary, model, data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--summary", type=Path, required=True)
    parser.add_argument("--turn-rate", type=float, default=.65)
    parser.add_argument("--descent-speed", type=float, default=.75)
    parser.add_argument("--walk-speed", type=float, default=.45)
    parser.add_argument("--hold-ticks", type=int, default=100)
    parser.add_argument("--video", type=Path, default=None,
                        help="optional MP4 path (960x540 + 64 px band, 2x playback)")
    parser.add_argument("--speed-factor", type=float, default=2.0,
                        help="playback speed for --video: one frame per speed_factor/25 s")
    args = parser.parse_args()
    if args.summary.exists():
        parser.error("use a new summary path")
    if args.video is not None and args.video.exists():
        parser.error("use a new video path")
    args.summary.parent.mkdir(parents=True, exist_ok=True)
    if args.video is None:
        summary, _, _ = run_course(turn_rate=args.turn_rate, descent_speed=args.descent_speed,
                                   walk_speed=args.walk_speed, hold_ticks=args.hold_ticks)
    else:
        import tempfile

        from terrain_nav.tools.day_record_wood_full import Recorder

        marks = args.video.with_name(args.video.stem + "_frames")
        marks.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix="terrain_course_record_") as folder:
            video = Path(folder) / "course.mp4"
            recorder = Recorder(video, args.speed_factor)
            try:
                summary, _, _ = run_course(turn_rate=args.turn_rate,
                                           descent_speed=args.descent_speed,
                                           walk_speed=args.walk_speed,
                                           hold_ticks=args.hold_ticks,
                                           observe_frame=recorder, still_dir=marks)
            finally:
                recorder.close()
            import cv2
            import shutil
            reader = cv2.VideoCapture(str(video))
            try:
                expected = (Recorder.view_height + Recorder.band_height, Recorder.width, 3)
                ok, first = reader.read()
                assert ok and first.shape == expected, (ok, first.shape, expected)
                assert int(reader.get(cv2.CAP_PROP_FRAME_COUNT)) == recorder.frame_count
            finally:
                reader.release()
            with video.open("rb") as source, args.video.open("xb") as target:
                shutil.copyfileobj(source, target)
        summary["frames"] = recorder.frame_count
        summary["video_s"] = recorder.frame_count / Recorder.fps
        summary["video"] = str(args.video)
    print(json.dumps(summary, ensure_ascii=False, default=float), flush=True)
    with args.summary.open("x", encoding="utf-8") as stream:
        json.dump(summary, stream, ensure_ascii=False, indent=2, allow_nan=False, default=float)


if __name__ == "__main__":
    main()
