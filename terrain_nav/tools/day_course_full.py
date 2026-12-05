"""Run the whole competition course as one continuous simulation.

Stage order (one MuJoCo model, one initialization):

1. right-foot-first climb of the competition stairs (28 segments)
2. 10-round platform centering (40 foot replants)
3. stock-policy 90-degree turn
4. compound-ramp descent
5. flat runway walk through the rotated arch to the finish

Stages 1-4 are the validated wood chain; stage 5 is the stock walking policy on
the flat area after the ramp. The course scene (`competition_course`) places the
arch on that final runway and extends the field south so the walk has room.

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
from terrain_nav.diagnostics.competition.audit_competition_platform_turn import turn_from_state
from terrain_nav.diagnostics.competition.audit_competition_wood_descent import descend
from terrain_nav.diagnostics.competition.audit_stair_roundtrip_phase1 import first_descent
from terrain_nav.sim.run_sim import robot_pose

SCENE = "competition_course"
ARCH_CENTER_X = 2.75
ARCH_ENTRY_Y = -3.15
ARCH_EXIT_Y = -4.05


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
    descent = descend(saved, model, data, speed=descent_speed, hold_ticks=hold_ticks,
                      observe_frame=observe_frame)
    final = descent["rows"][-1]
    summary["descent"] = {"passed": bool(descent["passed"]), "abort": descent["abort"],
                          "final_pose": final["pose"], "body_z_m": final["body_z"],
                          "time_s": float(data.time)}
    if not descent["passed"]:
        raise SystemExit(f"descent failed: {descent['abort']}")
    still("4_descent_end")

    # --- flat runway: stock policy walks through the arch ----------------- #
    chapter("⑤ 平地穿拱洞")
    wall_ids = {i for i in range(model.ngeom) if model.geom(i).name.startswith("arch_wall")}
    controller = PolicyController(model, data)
    inside, wall_contacts, min_z = [], set(), 1.0
    exit_y = None
    ticks = 0
    for ticks in range(500):
        controller.set_command(walk_speed, 0., 0.)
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
        if ARCH_EXIT_Y <= pose[1] <= ARCH_ENTRY_Y:
            inside.append((float(pose[0]), float(pose[1])))
        if pose[1] < ARCH_EXIT_Y - 0.05:
            exit_y = float(pose[1])
        if pose[1] <= -4.55:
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
    lateral = max((abs(x - ARCH_CENTER_X) for x, _ in inside), default=None)
    summary["arch"] = {
        "ticks": ticks + 1,
        "inside_frames": len(inside),
        "max_lateral_offset_m": lateral,
        "exit_y_m": exit_y,
        "final_pose": [float(v) for v in final_pose],
        "min_body_z_m": min_z,
        "wall_contacts": sorted(int(i) for i in wall_contacts),
        "time_s": float(data.time),
        "passed": bool(len(inside) > 20 and exit_y is not None and lateral is not None
                       and lateral <= 0.45 and not wall_contacts and min_z > 0.20
                       and final_pose[1] <= -4.3),
    }
    still("5_arch_exit")
    summary["passed"] = all(summary[k]["passed"] for k in ("climb", "turn", "descent", "arch"))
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
