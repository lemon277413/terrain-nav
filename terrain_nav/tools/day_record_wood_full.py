"""Record the complete competition_wood chain (climb -> center -> turn -> ramp) as one MP4.

One MuJoCo model is kept alive across all four stages, so the video is a single
continuous simulation: right-foot-first climb (28 segments), 10-round platform
centering (40 foot replants), stock-policy 90-degree turn and the compound-ramp
descent, all on the same physics state.

The recorded run is real: every controller runs at its normal step size; the
only knob is playback speed (default 2x, i.e. one written frame per 80 ms of
simulated time).

Run from the repository root:
    python -m terrain_nav.tools.day_record_wood_full \
        --output terrain_nav/runs/claude_followup_record_wood/wood_full.mp4
"""

from __future__ import annotations

import argparse
import json
import re
import shutil
import tempfile
from pathlib import Path

import cv2
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from terrain_nav.diagnostics.competition.audit_competition_platform_center import center
from terrain_nav.diagnostics.competition.audit_competition_platform_turn import turn_from_state
from terrain_nav.diagnostics.competition.audit_competition_wood_descent import descend
from terrain_nav.diagnostics.competition.audit_stair_roundtrip_phase1 import first_descent

FEET = ("左前", "右前", "左后", "右后")
PHASE_LABELS = {
    "initial_hold": "初始站姿",
    "hold_current_support": "保持当前站姿",
    "first_descent_swing": "逐足登台",
    "ascent_swing": "逐足上台阶",
    "shift_for_second_tread": "移重准备下一级",
    "transfer_on_four": "四足整体移重",
    "hold_transfer": "四足承重保持",
    "down_forefoot_prestep": "前足预摆",
    "second_tread_hold": "落地承重确认",
    "advance": "前移至平台中心",
    "center_hold": "平台停驻",
    "turn": "左转 90°（原厂策略）",
    "turn_fine": "航向微调",
    "turn_hold": "航向保持",
    "flat_turn": "坡底右转 90°（原厂策略）",
    "flat_turn_fine": "航向微调",
    "flat_turn_hold": "航向保持",
    "ramp_descent": "复合坡道下行",
    "exit_hold": "出口停驻",
    "arch_walk": "平地穿拱洞（原厂策略）",
}


def phase_label(row):
    phase = str(row.get("phase", ""))
    match = re.fullmatch(r"center_round_(\d+)_foot_(\d)", phase)
    if match:
        return f"平台居中 · 第{int(match.group(1)) + 1}轮 · {FEET[int(match.group(2))]}足"
    return PHASE_LABELS.get(phase, phase)


class Recorder:
    width = 960
    view_height = 540
    band_height = 64
    fps = 25

    def __init__(self, filename, speed=2.0):
        self.speed = speed
        self.writer = cv2.VideoWriter(str(filename), cv2.VideoWriter_fourcc(*"mp4v"), self.fps,
                                      (self.width, self.view_height + self.band_height))
        if not self.writer.isOpened():
            raise RuntimeError("OpenCV could not open the MP4 writer")
        self.renderer = None
        self.next_t = 0.
        self.frame_count = 0
        self.font = ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", 22)
        self.details = ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", 17)
        self.chapter = ""
        self.last_image = None

    def set_chapter(self, chapter):
        self.chapter = chapter

    def save_still(self, folder, name):
        if self.last_image is not None:
            cv2.imwrite(str(Path(folder) / f"{name}.png"), self.last_image)

    def __call__(self, model, data, row):
        stamp = float(row["time_s"])
        if stamp + 1e-8 < self.next_t:
            return
        if self.renderer is None:
            model.vis.global_.offwidth = self.width
            model.vis.global_.offheight = self.view_height
            self.renderer = mujoco.Renderer(model, height=self.view_height, width=self.width)
            self.camera = mujoco.MjvCamera()
            self.camera.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            self.camera.trackbodyid = model.body("link_trunk").id
            self.camera.distance = 3.0
            self.camera.azimuth = 30.
            self.camera.elevation = -24.
            self.camera.lookat[:] = [2.0, 0., .30]
        self.renderer.update_scene(data, camera=self.camera)
        frame = Image.new("RGB", (self.width, self.view_height + self.band_height), (19, 25, 32))
        frame.paste(Image.fromarray(self.renderer.render()))
        draw = ImageDraw.Draw(frame)
        draw.text((22, self.view_height + 3), self.chapter, font=self.font, fill=(241, 245, 250))
        draw.text((22, self.view_height + 33), phase_label(row), font=self.details, fill=(181, 204, 223))
        pose = row.get("pose") or row.get("xyz_m")
        x, y = (float(pose[0]), float(pose[1])) if pose else (float(data.qpos[0]), float(data.qpos[1]))
        draw.text((self.width - 330, self.view_height + 3),
                  f"t = {stamp:6.2f} s   x = {x:.2f} m   y = {y:.2f} m",
                  font=self.details, fill=(241, 245, 250))
        draw.text((self.width - 145, self.view_height + 33), f"{self.speed:g}× 回放",
                  font=self.details, fill=(140, 160, 180))
        image = cv2.cvtColor(np.asarray(frame), cv2.COLOR_RGB2BGR)
        self.writer.write(image)
        self.last_image = image
        self.frame_count += 1
        self.next_t = self.frame_count * self.speed / self.fps

    def close(self):
        self.writer.release()
        if self.renderer is not None:
            self.renderer.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--start-y", type=float, default=0.)
    parser.add_argument("--rounds", type=int, default=10)
    parser.add_argument("--turn-rate", type=float, default=.65)
    parser.add_argument("--turn-stop-error", type=float, default=.02)
    parser.add_argument("--descent-speed", type=float, default=.75)
    parser.add_argument("--hold-ticks", type=int, default=100)
    parser.add_argument("--speed-factor", type=float, default=2.0,
                        help="playback speed: one frame per speed_factor/25 s of simulation")
    parser.add_argument("--summary", type=Path, default=None,
                        help="optional JSON summary path (default: next to the video)")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("use a new output path")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    summary_path = args.summary or args.output.with_suffix(".json")

    captured = {}
    def checkpoint(label, state, surfaces):
        if label == "platform_arrival":
            captured.update(state=state, surfaces=[int(g) for g in surfaces],
                            time_s=float(state["data"].time))

    summary = {"scene": "competition_wood", "start_y": args.start_y,
               "turn_rate": args.turn_rate, "descent_speed": args.descent_speed,
               "hold_ticks": args.hold_ticks, "speed_factor": args.speed_factor}
    with tempfile.TemporaryDirectory(prefix="terrain_wood_record_") as folder:
        video = Path(folder) / "wood.mp4"
        recorder = Recorder(video, args.speed_factor)
        marks = args.output.with_name(args.output.stem + "_frames")
        marks.mkdir(exist_ok=True)
        try:
            recorder.set_chapter("① 右脚先迈连续登台")
            run = first_descent(
                True, 1, args.start_y, chain=True, rear_prestep=True, up_entry=True, transfer=True,
                ascent_levels=4, ascent_lower_shift=True, ascent_torque_margin=True,
                ascent_rear_offset=.05, ascent_backshift=True, competition_entry=True,
                competition_scene="competition_wood", lift_transfer=True, left_rear_offset=.05,
                competition_yaw=True, final_rear_offset=0., stage13_measured_yaw=False,
                final_platform_measured_yaw=False, platform_rise_limit=.02,
                checkpoint=checkpoint, observe_frame=recorder)
            if "state" not in captured:
                raise SystemExit("climb did not reach the platform")
            steps = run.get("steps", [])
            summary["climb"] = {"segments": len(steps),
                                "stable": sum(bool((s.get("following_stage") or {}).get("landing_stable"))
                                              for s in steps),
                                "time_s": captured["time_s"]}
            if len(steps) != 28 or summary["climb"]["stable"] != 28:
                raise SystemExit("climb did not reproduce 28/28")
            recorder.save_still(marks, "1_platform_arrival")
            state = captured["state"]
            model, data = state["model"], state["data"]
            saved = {"scene": "competition_wood", "pitch": state["pitch"],
                     "surfaces": captured["surfaces"], "time_s": captured["time_s"],
                     "competition": None}
            recorder.set_chapter("② 平台居中")
            stages, abort = center(saved, model, data, args.rounds, .04, True, landing_probe=True,
                                   front_x=2.76, rear_x=2.59, observe_frame=recorder)
            summary["center"] = {"stages": len(stages),
                                 "stable": sum(bool(s["landing_stable"]) for s in stages),
                                 "abort": abort, "time_s": float(data.time)}
            if abort is not None:
                raise SystemExit(f"centering failed: {abort}")
            recorder.save_still(marks, "2_centered")
            recorder.set_chapter("③ 平台 90° 转向")
            turn_result = turn_from_state(saved, model, data, args.turn_rate,
                                          turn_stop_error=args.turn_stop_error, hold_feedback=True,
                                          observe_frame=recorder)
            summary["turn"] = {"passed": bool(turn_result["passed"]), "abort": turn_result["abort"],
                               "yaw_error_deg": float(abs(turn_result["rows"][-1]["pose"][2] + np.pi / 2)
                                                      * 180. / np.pi),
                               "time_s": float(data.time)}
            if not turn_result["passed"]:
                raise SystemExit(f"turn failed: {turn_result['abort']}")
            recorder.save_still(marks, "3_turned")
            recorder.set_chapter("④ 复合坡道下行")
            descent = descend(saved, model, data, speed=args.descent_speed, hold_ticks=args.hold_ticks,
                              observe_frame=recorder)
            final = descent["rows"][-1]
            summary["descent"] = {"passed": bool(descent["passed"]), "abort": descent["abort"],
                                  "final_pose": final["pose"], "body_z_m": final["body_z"],
                                  "time_s": float(data.time)}
            if not descent["passed"]:
                raise SystemExit(f"descent failed: {descent['abort']}")
            recorder.save_still(marks, "4_descent_end")
        finally:
            recorder.close()
        reader = cv2.VideoCapture(str(video))
        try:
            expected = (Recorder.view_height + Recorder.band_height, Recorder.width, 3)
            success, first_frame = reader.read()
            assert success and first_frame.shape == expected, (success, first_frame.shape, expected)
            reader.set(cv2.CAP_PROP_POS_FRAMES, recorder.frame_count - 1)
            success, _ = reader.read()
            assert success and int(reader.get(cv2.CAP_PROP_FRAME_COUNT)) == recorder.frame_count
        finally:
            reader.release()
        with video.open("rb") as source, args.output.open("xb") as target:
            shutil.copyfileobj(source, target)
    summary["frames"] = recorder.frame_count
    summary["video_s"] = recorder.frame_count / recorder.fps
    summary["last_sim_time_s"] = float(data.time)
    with summary_path.open("x", encoding="utf-8") as stream:
        json.dump(summary, stream, ensure_ascii=False, indent=2, allow_nan=False)
    print(json.dumps(summary, ensure_ascii=False), flush=True)
    print(f"{recorder.frame_count} frames, {summary['video_s']:.1f} s, {args.output}", flush=True)


if __name__ == "__main__":
    main()
