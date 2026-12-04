import mujoco
import numpy as np
import pytest

from terrain_nav.adapters.sim_mujoco.scenarios import SceneParams, compile_scene, scene_height_at


def test_symmetric_stairs_height_matches_collision_geometry():
    params = SceneParams(stair_count=4, stair_rise=.064, stair_tread=.27, stair_platform_length=1.25)
    length = 2 * params.stair_count * params.stair_tread + params.stair_platform_length
    model, data = compile_scene("stairs_symmetric", params)
    mujoco.mj_forward(model, data)
    distance_from_front = [(i + .5) * params.stair_tread for i in range(params.stair_count)]
    locations = [(params.start_x + offset, (i + 1) * params.stair_rise)
                 for i, offset in enumerate(distance_from_front)]
    locations += [(params.start_x + length - offset, (i + 1) * params.stair_rise)
                  for i, offset in enumerate(distance_from_front)]
    locations += [(params.start_x + length / 2, params.stair_count * params.stair_rise),
                  (params.start_x + length + .15, 0.)]
    geom = np.empty(1, dtype=np.int32)
    for x, height in locations:
        ray_distance = mujoco.mj_ray(model, data, np.array([x, 0., 2.]), np.array([0., 0., -1.]),
                                     None, 1, -1, geom)
        assert 2. - ray_distance == pytest.approx(height)
        assert scene_height_at("stairs_symmetric", x, params) == pytest.approx(height)
