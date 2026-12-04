"""D2: raw-depth tread identification for non-default staircases (0.10/0.20).

Reuses the detection helpers from `probe_staircase` but builds the scene with
explicit `SceneParams`, so the 0.10/0.20 claim is measured rather than inferred.
Read-only diagnostic.

Run:
    python -m terrain_nav.tools.day_stair_raw --output <followup>/d2_raw_010_020.json
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "glfw")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from terrain_nav.adapters.sim_mujoco.controller import reset_for_policy  # noqa: E402
from terrain_nav.adapters.sim_mujoco.model import DepthCamera  # noqa: E402
from terrain_nav.adapters.sim_mujoco.scenarios import SceneParams, compile_scene  # noqa: E402
from terrain_nav.core.perception.depth import backproject, body_to_world, optical_to_body  # noqa: E402
from terrain_nav.sim.run_sim import CAMERA_T, robot_pose  # noqa: E402
from terrain_nav.tools.probe_staircase import (  # noqa: E402
    _count_rises,
    _depth_plateaus,
    _scan_estimated_direction,
)

POSES = ((0.65, 0.354, 0), (0.65, 0.354, 20), (0.65, 0.354, 47))


def run(params: SceneParams):
    model, data = compile_scene("stairs", params)
    cam = DepthCamera(model, width=320, height=240)
    K = cam.intrinsics()
    rows = []
    try:
        for start_x, start_y, yaw in POSES:
            reset_for_policy(model, data, xy=(start_x, start_y))
            half = np.deg2rad(yaw) / 2
            data.qpos[3:7] = [np.cos(half), 0.0, 0.0, np.sin(half)]
            mujoco.mj_forward(model, data)
            depth = cam.render_depth(data)
            optical = backproject(depth, K, min_range=0.25, max_range=5.0)
            pose = robot_pose(data)
            world = body_to_world(optical_to_body(optical, CAMERA_T), pose,
                                  height=float(data.qpos[2]))
            x, y, z = world.T
            treads = []
            for i in range(params.stair_count):
                center = params.start_x + (i + 0.5) * params.stair_tread
                height = (i + 1) * params.stair_rise
                inside = ((np.abs(x - center) <= 0.3 * params.stair_tread)
                          & (np.abs(y) <= 0.25 * params.stair_width))
                values = z[inside]
                hit = int(np.count_nonzero(np.abs(values - height) <= 0.02))
                treads.append({
                    "tread": i + 1, "expected_height": round(height, 3),
                    "points": int(values.size),
                    "fraction": round(hit / values.size, 3) if values.size else None,
                    "median_height": round(float(np.median(values)), 3) if values.size else None,
                })
            plateaus = _depth_plateaus(world, start_x)
            rows.append({
                "rise": params.stair_rise, "tread": params.stair_tread,
                "start_x": start_x, "yaw_deg": yaw,
                "treads": treads,
                "candidate_rises": _count_rises(plateaus),
                "estimated": _scan_estimated_direction(world, pose),
                "plateaus": plateaus,
            })
    finally:
        cam.close()
    return rows


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--output", type=Path, required=True)
    args = ap.parse_args()
    if args.output.exists():
        ap.error("--output must name a new file")

    cases = [SceneParams(stair_rise=0.10, stair_tread=0.20),
             SceneParams(stair_rise=0.15, stair_tread=0.30)]
    out = []
    for p in cases:
        out.append({"rise": p.stair_rise, "tread": p.stair_tread, "rows": run(p)})
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(out, stream, indent=1)
    print(json.dumps([
        {"rise": c["rise"], "tread": c["tread"],
         "views": [{"yaw": r["yaw_deg"], "visible_treads":
                    [t["tread"] for t in r["treads"] if t["points"] > 0],
                    "rises": r["candidate_rises"],
                    "estimated": None if r["estimated"] is None else r["estimated"].get("step_ratio")}
                   for r in c["rows"]]}
        for c in out
    ], ensure_ascii=False))


if __name__ == "__main__":
    main()
