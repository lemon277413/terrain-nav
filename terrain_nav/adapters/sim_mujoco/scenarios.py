"""Procedural competition scenes for the MuJoCo adapter.

The stock robot starts at the origin, heading +x. Competition geometry is
generated from provisional, survey-adjustable parameters.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import mujoco
import numpy as np

from terrain_nav.adapters.sim_mujoco.competition import (
    COMPETITION_SCENES,
    CompetitionParams,
    add_competition_terrain,
)
from terrain_nav.adapters.sim_mujoco.model import ROBOT_XML, _add_camera

SCENES = ("flat", "slope", "stairs", "stairs_symmetric", "obstacle", "narrow", "goal", *COMPETITION_SCENES)


@dataclass(frozen=True)
class SceneParams:
    slope_deg: float = 12.0
    slope_length: float = 2.5
    slope_width: float = 1.4

    stair_count: int = 6
    stair_rise: float = 0.15
    stair_tread: float = 0.30
    stair_width: float = 1.5
    # The stairs lead onto a platform at the top height, so the goal (4.0, 0)
    # lies on it instead of 0.9 m below the last riser.
    stair_platform_length: float = 1.9

    obstacle_count: int = 6
    obstacle_seed: int = 0

    narrow_width: float = 0.90
    narrow_length: float = 4.0

    goal_x: float = 4.0

    start_x: float = 1.5  # where the feature begins, ahead of the robot
    competition: CompetitionParams = field(default_factory=CompetitionParams)


def _box(spec, pos, size, rgba=(0.45, 0.45, 0.5, 1.0), quat=None):
    geom = spec.worldbody.add_geom()
    geom.type = mujoco.mjtGeom.mjGEOM_BOX
    geom.size = list(size)
    geom.pos = list(pos)
    if quat is not None:
        geom.quat = list(quat)
    geom.rgba = list(rgba)
    return geom


def _yaw_quat(yaw: float) -> list[float]:
    return [float(np.cos(yaw / 2)), 0.0, 0.0, float(np.sin(yaw / 2))]


def _pitch_quat(pitch: float) -> list[float]:
    return [float(np.cos(pitch / 2)), 0.0, float(np.sin(pitch / 2)), 0.0]


def build_spec(kind: str, params: SceneParams | None = None) -> mujoco.MjSpec:
    if kind not in SCENES:
        raise ValueError(f"unknown scene {kind!r}; expected one of {SCENES}")
    p = params or SceneParams()

    spec = mujoco.MjSpec.from_file(str(ROBOT_XML))
    _add_camera(spec.body("link_trunk"))

    if kind in COMPETITION_SCENES:
        add_competition_terrain(spec, kind, p.competition)

    elif kind == "flat":
        pass

    elif kind == "slope":
        theta = np.deg2rad(p.slope_deg)
        length = p.slope_length
        half = length / 2.0
        # Centre is placed so the lower edge sits on the floor.
        cx = p.start_x + half * np.cos(theta)
        cz = half * np.sin(theta) + 0.02
        _box(
            spec,
            pos=(cx, 0.0, cz),
            size=(half, p.slope_width / 2.0, 0.02),
            quat=_pitch_quat(-theta),
            rgba=(0.4, 0.45, 0.4, 1.0),
        )

    elif kind in ("stairs", "stairs_symmetric"):
        for i in range(p.stair_count):
            h = (i + 1) * p.stair_rise
            _box(
                spec,
                pos=(p.start_x + i * p.stair_tread + p.stair_tread / 2.0, 0.0, h / 2.0),
                size=(p.stair_tread / 2.0, p.stair_width / 2.0, h / 2.0),
                rgba=(0.45, 0.4, 0.35, 1.0),
            )
        # A staircase must LEAD somewhere. Without a platform the run ends in a
        # 0.9 m cliff with the goal on the floor beyond it, so the only route is
        # around the side and the scene cannot test climbing at all. The
        # platform keeps the top surface continuous to the goal area.
        top_h = p.stair_count * p.stair_rise
        x_start = p.start_x + p.stair_count * p.stair_tread
        _box(
            spec,
            pos=(x_start + p.stair_platform_length / 2.0, 0.0, top_h / 2.0),
            size=(p.stair_platform_length / 2.0, p.stair_width / 2.0, top_h / 2.0),
            rgba=(0.45, 0.4, 0.35, 1.0),
        )
        if kind == "stairs_symmetric":
            descent_start = x_start + p.stair_platform_length
            for i in range(p.stair_count):
                height = (p.stair_count - i) * p.stair_rise
                _box(spec, pos=(descent_start + (i + .5) * p.stair_tread, 0., height / 2.),
                     size=(p.stair_tread / 2., p.stair_width / 2., height / 2.),
                     rgba=(0.45, 0.4, 0.35, 1.0))

    elif kind == "obstacle":
        rng = np.random.default_rng(p.obstacle_seed)
        for _ in range(p.obstacle_count):
            x = p.start_x + rng.uniform(0.0, 3.5)
            y = rng.uniform(-1.2, 1.2)
            sx, sy, sz = rng.uniform(0.10, 0.30, size=3)
            _box(spec, pos=(x, y, sz), size=(sx, sy, sz), rgba=(0.6, 0.35, 0.3, 1.0))

    elif kind == "narrow":
        half_w = p.narrow_width / 2.0
        wall_t = 0.10
        cx = p.start_x + p.narrow_length / 2.0
        for sign in (-1.0, 1.0):
            _box(
                spec,
                pos=(cx, sign * (half_w + wall_t), 0.30),
                size=(p.narrow_length / 2.0, wall_t, 0.30),
                rgba=(0.35, 0.4, 0.5, 1.0),
            )

    elif kind == "goal":
        _box(
            spec,
            pos=(p.goal_x, 0.0, 0.005),
            size=(0.35, 0.35, 0.005),
            rgba=(0.2, 0.75, 0.3, 1.0),
        )

    return spec


def compile_scene(kind: str, params: SceneParams | None = None) -> tuple[mujoco.MjModel, mujoco.MjData]:
    spec = build_spec(kind, params)
    model = spec.compile()
    model.opt.timestep = 0.005
    data = mujoco.MjData(model)
    return model, data


def scene_height_at(kind: str, x: float, params: SceneParams | None = None) -> float:
    """Analytic terrain height, used to place the robot and to score mapping."""
    p = params or SceneParams()
    if x < p.start_x:
        return 0.0
    dx = x - p.start_x
    if kind == "slope":
        theta = np.deg2rad(p.slope_deg)
        return float(min(dx * np.tan(theta), p.slope_length * np.tan(theta)))
    if kind == "stairs":
        i = int(dx // p.stair_tread)
        if i >= p.stair_count:
            return float(p.stair_count * p.stair_rise)
        return float((i + 1) * p.stair_rise)
    if kind == "stairs_symmetric":
        ascent_length = p.stair_count * p.stair_tread
        total_length = 2 * ascent_length + p.stair_platform_length
        if dx >= total_length:
            return 0.0
        from_edge = min(dx, total_length - dx)
        return float(min(int(from_edge // p.stair_tread) + 1, p.stair_count) * p.stair_rise)
    return 0.0
