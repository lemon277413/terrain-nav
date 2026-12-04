"""Quantify nominal stance and envelope room at diagnostic slope landings."""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from terrain_nav.adapters.sim_mujoco.controller import reset_for_policy
from terrain_nav.adapters.sim_mujoco.scenarios import SceneParams, compile_scene
from terrain_nav.core.planning.footprint import FootprintSpec
from terrain_nav.tools.probe_slope_transition import _compile_probe_scene


def extents(points, padding):
    yaw = np.deg2rad(np.linspace(-10, 10, 4001))
    c, s = np.cos(yaw), np.sin(yaw)
    x = points[:, 0, None] * c - points[:, 1, None] * s
    y = points[:, 0, None] * s + points[:, 1, None] * c
    pad = padding[:, None]
    return -float(np.min(x - pad)), float(np.max(x + pad)), float(np.max(abs(y) + pad))


def audit(label, model, data, limits, height):
    reset_for_policy(model, data)
    feet = [i for i in range(model.ngeom) if model.geom_type[i] == mujoco.mjtGeom.mjGEOM_SPHERE
            and model.body(int(model.geom_bodyid[i])).name.endswith("_calf")]
    if len(feet) != 4:
        raise RuntimeError("Expected the four foot spheres")
    foot_xy = data.geom_xpos[feet, :2].copy()
    foot_r = model.geom_size[feet, 0]
    reset_for_policy(model, data, xy=(-3., 0.))
    spec = FootprintSpec()
    a, b = spec.length / 2 + spec.margin, spec.width / 2 + spec.margin
    corners = np.array([[-a, -b], [-a, b], [a, -b], [a, b]])
    ranges = {}
    envelopes = {"nominal_feet": extents(foot_xy, foot_r),
                 "continuous_footprint": extents(corners, np.zeros(4))}
    for name, (rear, front, side) in envelopes.items():
        lo, hi = float(limits[0] + rear + 0.15), float(limits[1] - front - 0.15)
        ranges[name] = {"rear": rear, "front": front, "side": side, "min_goal_x": lo,
                        "max_goal_x": hi, "min_half_width_at_centerline": side + 0.15,
                        "default_x4_fits": lo <= 4.0 <= hi}
    rays = {}
    for center in (4., 4.6):
        heights = []
        for x, y in foot_xy + [center, 0.]:
            gid = np.full(1, -1, np.int32)
            dist = mujoco.mj_ray(model, data, np.array([x, y, 2.]), np.array([0., 0., -1.]),
                                 None, 1, -1, gid)
            heights.append(float(2. - dist) if dist >= 0 else None)
        rays[str(center)] = heights
    return {"case": label, "landing_x_limits": [float(v) for v in limits], "landing_z": float(height),
            "ranges": ranges, "nominal_foot_center_ray_z": rays}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("use a new output file")
    rows = []
    for angle in (6., 12.):
        params = SceneParams(slope_deg=angle)
        length = 1.3
        model, data, _ = _compile_probe_scene(params, False, False, platform_length=length)
        theta = np.deg2rad(angle)
        crest = params.start_x + params.slope_length * np.cos(theta) - 0.02 * np.sin(theta)
        height = params.slope_length * np.sin(theta) + 0.02 * (1 + np.cos(theta))
        rows.append(audit(f"{angle:g}deg_probe_platform", model, data, [crest, crest + length], height))
    params = SceneParams()
    model, data = compile_scene("stairs", params)
    start = params.start_x + params.stair_count * params.stair_tread
    rows.append(audit("stock_stairs", model, data, [start, start + params.stair_platform_length],
                      params.stair_count * params.stair_rise))
    payload = json.dumps(rows, allow_nan=False, indent=2)
    with args.output.open("x", encoding="utf-8") as stream:
        stream.write(payload + "\n")
    print(payload)


if __name__ == "__main__":
    main()
