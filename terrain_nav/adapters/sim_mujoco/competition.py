"""Survey-adjustable obstacle geometry shared by the competition scenes."""

from __future__ import annotations

from dataclasses import dataclass, replace
from math import cos, pi, sin, sqrt
from typing import ClassVar

import mujoco

COMPETITION_SCENES = (
    "competition_stairs", "competition_ramp", "competition_arch",
    "competition_wood", "competition_arena", "competition_course",
)

WOOD = (0.76, 0.57, 0.36, 1.0)
ARCH = (0.52, 0.31, 0.16, 1.0)
FENCE = (0.85, 0.85, 0.81, 1.0)


@dataclass(frozen=True)
class CourseParams:
    """Measured venue dimensions for ``competition_course`` (2026-12-05).

    The venue is rotated into the model frame: venue north = model +X, venue
    west = model +Y, so the stairs stay on the platform's -X side and the ramp
    on -Y, exactly the frame the validated chain controllers expect.
    """

    # Stairs: three treads, risers 80/85/80, then 75 up to the 320 platform.
    stair_tops: tuple[float, ...] = (0.080, 0.165, 0.245)
    stair_tread: float = 0.140
    stair_width: float = 1.200
    platform_height: float = 0.320
    platform_size: tuple[float, float] = (1.200, 1.200)
    # Compound ramp, (s, z) from the low entrance up to the platform.
    ramp_width: float = 1.200
    ramp_length: float = 1.48965
    ramp_knots: tuple[tuple[float, float], ...] = (
        (0.404, 0.220), (0.724, 0.220), (0.836, 0.165), (1.051, 0.165),
    )
    # Round-arch approximation: no flat crown, eight roof facets.
    arch_width: float = 0.940
    arch_height: float = 0.900
    arch_wall_height: float = 0.600
    arch_crown_width: float = 0.0
    arch_depth: float = 0.780
    arch_thickness: float = 0.035
    arch_roof_segments: int = 8
    arch_entrance: tuple[float, float] = (1.46, -2.70)
    # 4.0 x 4.0 m clear field; fence centrelines sit half a thickness outside
    # the inner faces, so the platform's +X/+Y edges (3.45 / 0.60) stay flush.
    fences: tuple[tuple[str, float, float, float, float, int], ...] = (
        ("north", -0.5625, 0.6125, 3.4625, 0.6125, 1),
        ("east", 3.4625, -3.4125, 3.4625, 0.6125, 1),
        ("south", -0.5625, -3.4125, 3.4625, -3.4125, 1),
        ("west", -0.5625, -3.4125, -0.5625, 0.6125, 1),
    )


@dataclass(frozen=True)
class CompetitionParams:
    """Temporary dimensions in meters. Layout coordinates are in the world frame."""

    approach_x: float = 1.0
    stair_count: int = 4  # the shared platform is the highest step
    stair_tread: float = 0.18
    stair_width: float = 0.90
    # Optional per-step top heights (one per box below the platform); None keeps
    # the uniform (i + 1) * platform_height / stair_count spacing.
    stair_tops: tuple[float, ...] | None = None
    platform_height: float = 0.30
    platform_size: tuple[float, float] = (1.00, 0.90)  # X, Y in the combined layout
    platform_west_x: float = 2.25

    ramp_width: float = 1.00
    ramp_length: float = 2.00
    # Interior knots in local (distance from the low entrance, elevation).
    ramp_knots: tuple[tuple[float, float], ...] = (
        (0.55, 0.14), (1.00, 0.14), (1.18, 0.07), (1.43, 0.07),
    )

    arch_width: float = 0.90
    arch_height: float = 0.85
    arch_wall_height: float = 0.40
    arch_crown_width: float = 0.18
    arch_depth: float = 0.90
    arch_thickness: float = 0.035
    arch_roof_segments: int = 6
    arena_arch_entrance: tuple[float, float] = (0.25, -2.60)
    # ClassVar so ``dataclasses.asdict`` does not nest it into saved checkpoints
    # (the audit loaders rebuild CompetitionParams(**saved["competition"])).
    course: ClassVar[CourseParams] = CourseParams()

    fence_height: float = 0.50
    fence_thickness: float = 0.025
    # Named wall centerlines, in world coordinates, with their layer count.
    fences: tuple[tuple[str, float, float, float, float, int], ...] = (
        ("north_low", -0.80, 0.75, 2.15, 0.75, 1),
        ("north_high", 2.15, 0.75, 3.70, 0.75, 2),
        ("east_high", 3.70, -0.60, 3.70, 0.75, 2),
        ("east_low", 3.70, -3.45, 3.70, -0.60, 1),
        ("south", -0.80, -3.45, 3.70, -3.45, 1),
        ("west_south", -0.80, -3.45, -0.80, -0.55, 1),
        ("west_north", -0.80, 0.50, -0.80, 0.75, 1),
        ("divider", 2.15, -2.38, 2.15, -0.53, 1),
    )

    @property
    def ramp_profile(self) -> tuple[tuple[float, float], ...]:
        return ((0., 0.), *self.ramp_knots, (self.ramp_length, self.platform_height))

    def __post_init__(self):
        dimensions = (
            self.approach_x, self.stair_tread, self.stair_width, self.platform_height,
            *self.platform_size, self.ramp_width, self.ramp_length, self.arch_width,
            self.arch_height, self.arch_wall_height, self.arch_depth,
            self.arch_thickness, self.fence_height, self.fence_thickness,
        )
        if self.stair_count < 2 or not all(value > 0 for value in dimensions):
            raise ValueError("competition terrain needs positive dimensions and at least two stair levels")
        if self.stair_tops is not None:
            tops = self.stair_tops
            if (len(tops) != self.stair_count - 1
                    or any(top <= 0 or top >= self.platform_height for top in tops)
                    or any(b <= a for a, b in zip(tops, tops[1:]))):
                raise ValueError("stair_tops needs one increasing height per step below the platform")
        if self.arch_crown_width < 0:
            raise ValueError("arch crown width cannot be negative")
        if self.stair_width > self.platform_size[1] or self.ramp_width > self.platform_size[0]:
            raise ValueError("stair and ramp widths must fit their respective platform edges")
        if self.platform_west_x <= (self.stair_count - 1) * self.stair_tread:
            raise ValueError("combined stair entrance must be ahead of the robot")
        if self.arch_height <= self.arch_wall_height or self.arch_roof_segments < 4 or self.arch_roof_segments % 2:
            raise ValueError("arch roof needs positive rise and an even number of at least four facets")
        if self.arch_crown_width >= self.arch_width:
            raise ValueError("arch crown must leave room for the side facets")
        for (s0, z0), (s1, z1) in zip(self.ramp_profile, self.ramp_profile[1:]):
            if not (s0 < s1 and z0 >= 0 and z1 >= 0 and (z0 > 0 or z1 > 0)):
                raise ValueError("ramp knots must advance in distance and each section must have volume")


def _box(spec, name, x, y, z, length, width, height, color):
    spec.worldbody.add_geom(
        name=name, type=mujoco.mjtGeom.mjGEOM_BOX, pos=(x, y, z),
        size=(length / 2, width / 2, height / 2), rgba=color,
    )


def _prism(spec, name, profile, half_depth, origin, yaw, color):
    """Extrude a convex (x, z) outline along its local Y axis."""
    vertices = [
        component
        for y in (-half_depth, half_depth)
        for x, z in profile
        for component in (x, y, z)
    ]
    # MuJoCo constructs the closed hull of each convex section from its vertices.
    spec.add_mesh(name=name, uservert=vertices)
    spec.worldbody.add_geom(
        name=name, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name, pos=origin,
        quat=(cos(yaw / 2), 0., 0., sin(yaw / 2)), rgba=color,
    )


def _stairs(spec, p, platform_edge, tops=None):
    count = p.stair_count - 1
    start = platform_edge - count * p.stair_tread
    for i in range(count):
        top = tops[i] if tops is not None else (i + 1) * p.platform_height / p.stair_count
        _box(spec, f"stair_{i + 1}", start + (i + .5) * p.stair_tread, 0., top / 2,
             p.stair_tread, p.stair_width, top, WOOD)


def _platform(spec, p, x, y, length, width):
    _box(spec, "competition_platform", x, y, p.platform_height / 2,
         length, width, p.platform_height, WOOD)


def _ramp(spec, p, entrance, yaw):
    for i, ((s0, z0), (s1, z1)) in enumerate(zip(p.ramp_profile, p.ramp_profile[1:])):
        outline = tuple(dict.fromkeys(((s0, 0.), (s1, 0.), (s1, z1), (s0, z0))))
        _prism(spec, f"ramp_{i + 1}", outline, p.ramp_width / 2, (*entrance, 0.), yaw, WOOD)


def _arch(spec, p, entrance):
    x = entrance[0] + p.arch_depth / 2
    y = entrance[1]
    half_width = p.arch_width / 2
    thickness = p.arch_thickness
    for label, sign in (("south", -1), ("north", 1)):
        _box(spec, f"arch_wall_{label}", x, y + sign * (half_width + thickness / 2),
             p.arch_wall_height / 2, p.arch_depth, thickness, p.arch_wall_height, ARCH)

    # Extend the eave panels over the side walls so the roof meets them
    # without cutting the inner width or creating an open corner.
    side_facets = p.arch_roof_segments // 2
    half_crown = p.arch_crown_width / 2
    right = []
    for i in range(side_facets + 1):
        u = i / side_facets
        cross = half_crown + u * (half_width - half_crown)
        height = p.arch_wall_height + (p.arch_height - p.arch_wall_height) * sqrt(1 - u * u)
        right.append((cross, height))
    right.append((half_width + thickness, p.arch_wall_height))
    points = list(dict.fromkeys([(-x, z) for x, z in reversed(right)] + right))
    for i, ((x0, z0), (x1, z1)) in enumerate(zip(points, points[1:])):
        outline = ((x0, z0), (x1, z1), (x1, z1 + thickness), (x0, z0 + thickness))
        _prism(spec, f"arch_roof_{i + 1}", outline, p.arch_depth / 2, (x, y, 0.), pi / 2, ARCH)


def _fences(spec, p, fences=None):
    for name, x0, y0, x1, y1, layers in (fences if fences is not None else p.fences):
        if (x0 == x1) == (y0 == y1) or layers < 1:
            raise ValueError(f"fence {name!r} needs a nonzero axis-aligned segment and positive layers")
        height = layers * p.fence_height
        _box(spec, f"fence_{name}", (x0 + x1) / 2, (y0 + y1) / 2, height / 2,
             abs(x1 - x0) or p.fence_thickness, abs(y1 - y0) or p.fence_thickness, height, FENCE)


def add_competition_terrain(spec: mujoco.MjSpec, kind: str, p: CompetitionParams) -> None:
    """Add the selected terrain to a spec that already has a ground plane."""
    if kind == "competition_stairs":
        edge = p.approach_x + (p.stair_count - 1) * p.stair_tread
        length, width = p.platform_size
        _stairs(spec, p, edge)
        _platform(spec, p, edge + length / 2, 0., length, width)
    elif kind == "competition_ramp":
        _ramp(spec, p, (p.approach_x, 0.), yaw=0.)
        edge = p.approach_x + p.ramp_length
        width, length = p.platform_size
        _platform(spec, p, edge + length / 2, 0., length, width)
    elif kind == "competition_arch":
        _arch(spec, p, (p.approach_x, 0.))
    elif kind in ("competition_wood", "competition_arena", "competition_course"):
        q = p
        if kind == "competition_course":
            c = p.course
            q = replace(p, stair_tops=c.stair_tops, stair_tread=c.stair_tread,
                        stair_width=c.stair_width, platform_height=c.platform_height,
                        platform_size=c.platform_size, ramp_width=c.ramp_width,
                        ramp_length=c.ramp_length, ramp_knots=c.ramp_knots,
                        arch_width=c.arch_width, arch_height=c.arch_height,
                        arch_wall_height=c.arch_wall_height,
                        arch_crown_width=c.arch_crown_width, arch_depth=c.arch_depth,
                        arch_thickness=c.arch_thickness,
                        arch_roof_segments=c.arch_roof_segments)
        length, width = q.platform_size
        center_x = q.platform_west_x + length / 2
        _stairs(spec, q, q.platform_west_x, tops=q.stair_tops)
        _platform(spec, q, center_x, 0., length, width)
        _ramp(spec, q, (center_x, -width / 2 - q.ramp_length), yaw=pi / 2)
        if kind == "competition_arena":
            _arch(spec, q, q.arena_arch_entrance)
            _fences(spec, q)
        elif kind == "competition_course":
            _arch(spec, q, q.course.arch_entrance)
            _fences(spec, q, q.course.fences)
    else:
        raise ValueError(f"unknown competition scene {kind!r}")
