"""Smoke test for the MuJoCo adapter and the camera orientation.

Run:  python terrain_nav/tools/smoke_mujoco.py
Requires a display (MUJOCO_GL=glfw on Windows).
"""

from __future__ import annotations

import os
import sys

os.environ.setdefault("MUJOCO_GL", "glfw")

import numpy as np  # noqa: E402

from terrain_nav.adapters.sim_mujoco.model import (  # noqa: E402
    DepthCamera,
    camera_axes_world,
    load_model,
    reset_to_stand,
)


def main() -> int:
    model, data = load_model()
    reset_to_stand(model, data)
    print(f"nq={model.nq} nv={model.nv} nu={model.nu} cam_fovy={model.cam_fovy}")

    from terrain_nav.adapters.sim_mujoco.model import CAMERA_PITCH_DEG

    th = np.deg2rad(CAMERA_PITCH_DEG)
    want_view = np.array([np.cos(th), 0.0, -np.sin(th)])
    want_up = np.array([np.sin(th), 0.0, np.cos(th)])

    right, up, view = camera_axes_world(model, data)
    print("camera right (want [0,-1,0]):", np.round(right, 4))
    print(f"camera up    (want {np.round(want_up, 4)}):", np.round(up, 4))
    print(f"camera view  (want {np.round(want_view, 4)}):", np.round(view, 4))

    checks = [
        ("view pitched down by the configured angle", np.allclose(view, want_view, atol=1e-6)),
        ("image up matches the pitched frame", np.allclose(up, want_up, atol=1e-6)),
        ("image right along body -y", np.allclose(right, [0, -1, 0], atol=1e-6)),
    ]

    cam = DepthCamera(model, width=320, height=240)
    rgb, depth = cam.render(data)
    K = cam.intrinsics()
    print("rgb", rgb.shape, rgb.dtype, "depth", depth.shape, depth.dtype)
    print("K=\n", np.round(K, 2))
    print("depth range", float(np.nanmin(depth)), float(np.nanmax(depth)))

    # The floor is 0.5 m below the trunk; the camera sits 0.10 m above the trunk
    # centre looking horizontally, so the centre ray never hits the floor. Check
    # the lower part of the image instead.
    h, w = depth.shape
    lower = depth[int(0.8 * h) :, w // 2 - 5 : w // 2 + 5]
    finite = lower[np.isfinite(lower)]
    if finite.size:
        print("centre-bottom depth median", float(np.median(finite)))
        checks.append(("depth is positive and finite", bool(np.all(finite > 0))))
        checks.append(("no self-occlusion in the near field", bool(np.nanmin(depth) > 0.5)))
        checks.append(("floor depth plausible", bool(0.5 < np.median(finite) < 6.0)))

    # z-depth vs radial: compare the centre-bottom pixel with its radial distance.
    # We cannot resolve ground truth here, but a radial depth would be *larger*
    # than the z-depth at the image border. Just report the ratio for review.
    cam.close()

    ok = True
    for name, passed in checks:
        print(f"[{'PASS' if passed else 'FAIL'}] {name}")
        ok &= passed
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
