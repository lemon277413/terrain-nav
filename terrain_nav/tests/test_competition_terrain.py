import mujoco
import numpy as np
import pytest

from terrain_nav.adapters.sim_mujoco.competition import (
    COMPETITION_SCENES,
    CompetitionParams,
    add_competition_terrain,
)
from terrain_nav.adapters.sim_mujoco.scenarios import SceneParams, compile_scene


def _terrain_spec(kind, params=None):
    spec = mujoco.MjSpec()
    spec.worldbody.add_geom(name="ground", type=mujoco.mjtGeom.mjGEOM_PLANE, size=(5., 5., .1))
    add_competition_terrain(spec, kind, params or CompetitionParams())
    return spec


def _load(spec):
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def _ray(model, data, point, direction):
    geom = np.array([-1], dtype=np.int32)
    distance = mujoco.mj_ray(model, data, np.array(point, float), np.array(direction, float),
                             None, True, -1, geom)
    return distance, model.geom(int(geom[0])).name if distance >= 0 else None


def _height(model, data, x, y):
    distance, name = _ray(model, data, (x, y, 2.), (0., 0., -1.))
    assert distance >= 0
    return 2. - distance, name


@pytest.mark.parametrize("kind", COMPETITION_SCENES)
def test_robot_scene_compiles_and_starts_clear(kind):
    model, data = compile_scene(kind)
    mujoco.mj_forward(model, data)
    assert data.ncon == 0
    assert model.nu == 12
    mujoco.mj_step(model, data)
    assert np.isfinite(data.qpos).all()


def test_stairs_count_includes_platform_and_depth_is_configurable():
    terrain = CompetitionParams(stair_count=3, stair_tread=.22, platform_height=.24)
    model, data = compile_scene("competition_stairs", SceneParams(competition=terrain))
    mujoco.mj_forward(model, data)
    for x, height, name in ((1.11, .08, "stair_1"), (1.33, .16, "stair_2"),
                            (1.45, .24, "competition_platform")):
        assert _height(model, data, x, 0.) == (pytest.approx(height), name)
    hit = _ray(model, data, (.85, 0., .04), (1., 0., 0.))
    assert hit == (pytest.approx(.15), "stair_1")


@pytest.mark.parametrize("kind", ("competition_ramp", "competition_wood", "competition_arena"))
def test_ramp_keeps_fold_heights_and_connects_to_one_platform(kind):
    p = CompetitionParams()
    model, data = _load(_terrain_spec(kind, p))
    profile = p.ramp_profile
    for s in (0.001, .3, .55, .75, 1., 1.12, 1.18, 1.32, 1.43, 1.75, 1.999, 2.001):
        expected = np.interp(s, *zip(*profile))
        for lateral in (-.49, 0., .49):
            if kind == "competition_ramp":
                x, y = p.approach_x + s, lateral
            else:
                x, y = 2.75 + lateral, -2.45 + s
            assert _height(model, data, x, y)[0] == pytest.approx(expected, abs=2e-6)
    names = [model.geom(i).name for i in range(model.ngeom)]
    assert names.count("competition_platform") == 1
    if kind != "competition_ramp":
        assert _height(model, data, 2.249, 0.) == (pytest.approx(.225), "stair_3")
        assert _height(model, data, 2.251, 0.) == (pytest.approx(.30), "competition_platform")


def test_arch_has_open_ends_original_floor_and_roof_clearance():
    model, data = _load(_terrain_spec("competition_arch"))
    for x, sign in ((.8, 1.), (2.1, -1.)):
        assert _ray(model, data, (x, 0., .30), (sign, 0., 0.)) == (-1., None)
    assert _ray(model, data, (1.45, 0., .10), (0., 0., -1.)) == (pytest.approx(.10), "ground")
    roof, roof_name = _ray(model, data, (1.45, 0., .10), (0., 0., 1.))
    assert roof == pytest.approx(.75, abs=2e-6)
    assert roof_name.startswith("arch_roof_")
    assert _ray(model, data, (1.45, 0., .25), (0., 1., 0.)) == (pytest.approx(.45), "arch_wall_north")


def test_course_stairs_and_ramp_follow_measured_profile():
    p = CompetitionParams()
    c = p.course
    model, data = _load(_terrain_spec("competition_course", p))
    # Uneven risers: 80 / 165 / 245 below the 320 platform.
    for x, top, name in ((1.90, .080, "stair_1"), (2.04, .165, "stair_2"),
                         (2.18, .245, "stair_3"), (2.30, .320, "competition_platform")):
        assert _height(model, data, x, 0.) == (pytest.approx(top), name)
    # Measured compound-ramp profile from the low entrance at y=-2.08965.
    profile = ((0., 0.), *c.ramp_knots, (c.ramp_length, c.platform_height))
    ramp_y = -c.platform_size[1] / 2 - c.ramp_length
    for s in (0.001, .202, .404, .55, .724, .836, .95, 1.051, 1.25, 1.42, 1.489, 1.48965):
        expected = np.interp(s, *zip(*profile))
        for lateral in (-.49, 0., .49):
            assert _height(model, data, 2.85 + lateral, ramp_y + s)[0] == (
                pytest.approx(expected, abs=2e-6))


def test_course_arch_is_parallel_to_the_entry_axis():
    p = CompetitionParams()
    c = p.course
    model, data = _load(_terrain_spec("competition_course", p))
    cx = c.arch_entrance[0] + c.arch_depth / 2
    cy = c.arch_entrance[1]
    # Side walls stand north/south of the X tunnel, not across it.
    assert _ray(model, data, (cx, cy, .25), (0., 1., 0.)) == (
        pytest.approx(.47), "arch_wall_north")
    assert _ray(model, data, (cx, cy, .25), (0., -1., 0.)) == (
        pytest.approx(.47), "arch_wall_south")
    # Round-arch crown at 0.90 m. Sample off the crown seam (the roof_5/6
    # shared edge): a ray exactly on the seam can miss the mesh.
    roof, roof_name = _ray(model, data, (cx, cy + .06, .10), (0., 0., 1.))
    assert roof == pytest.approx(.795, abs=.002) and roof_name.startswith("arch_roof_")
    assert _ray(model, data, (cx, cy, .30), (1., 0., 0.)) == (
        pytest.approx(1.60), "fence_east")
    assert _ray(model, data, (cx, cy, .30), (-1., 0., 0.)) == (
        pytest.approx(2.40), "fence_west")
    # The north wall stays south of the ramp's low end.
    assert cy + c.arch_width / 2 + c.arch_thickness < (
        -c.platform_size[1] / 2 - c.ramp_length)


def test_arena_divider_turning_gap_and_variable_fence_height():
    model, data = _load(_terrain_spec("competition_arena"))
    assert _ray(model, data, (1.2, -1.5, .30), (1., 0., 0.))[1] == "fence_divider"
    assert _ray(model, data, (1.2, -2.65, .30), (1., 0., 0.))[1] == "fence_east_low"
    assert _ray(model, data, (2.75, .65, .75), (0., 1., 0.))[1] == "fence_north_high"
    assert _ray(model, data, (1., .65, .75), (0., 1., 0.)) == (-1., None)
    assert _ray(model, data, (0., 0., .15), (-1., 0., 0.)) == (-1., None)


@pytest.mark.parametrize(("kind", "point", "direction", "hit"), (
    ("competition_stairs", (.84, 0., .04), (1., 0., 0.), "stair_1"),
    ("competition_ramp", (1.3, 0., .25), (0., 0., -1.), "ramp_1"),
    ("competition_arch", (1.45, 0., .20), (0., 0., -1.), "ground"),
    ("competition_arch", (1.45, 0., .65), (0., 0., 1.), "arch_roof_"),
    ("competition_arch", (1.45, .25, .22), (0., 1., 0.), "arch_wall_north"),
    ("competition_arena", (1.95, -1.5, .30), (1., 0., 0.), "fence_divider"),
))
def test_collision_probe_contacts_geometry(kind, point, direction, hit):
    spec = _terrain_spec(kind)
    body = spec.worldbody.add_body(name="probe", pos=point, gravcomp=1.)
    body.add_joint(name="probe_joint", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=direction)
    body.add_geom(name="probe_geom", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=(.025, 0., 0.))
    model, data = _load(spec)
    data.qvel[0] = 1.
    probe_id = model.geom("probe_geom").id
    force = np.zeros(6)
    for _ in range(150):
        mujoco.mj_step(model, data)
        for index, contact in enumerate(data.contact):
            a, b = contact.geom
            if probe_id in (a, b):
                other = model.geom(int(b if a == probe_id else a)).name
                mujoco.mj_contactForce(model, data, index, force)
                assert other.startswith(hit)
                if force[0] > 0:
                    return
    pytest.fail(f"probe did not collide with {hit}")
