"""MuJoCo adapter: load the official Dobot quadruped and attach a depth camera.

The model ships without any camera, so one is added programmatically with
MjSpec. MuJoCo cameras look along their own -Z with +Y as image up, so looking
along body +X with an upright image requires:

    x_cam = ( 0, -1,  0)   image right = body -Y (the robot's right)
    y_cam = ( 0,  0,  1)   image up    = body +Z
    z_cam = (-1,  0,  0)   view dir    = -x_cam? no: view = -z_cam = body +X

which is the quaternion (w, x, y, z) = (0.5, 0.5, -0.5, -0.5).

This is verified numerically by ``tools/smoke_mujoco.py`` rather than trusted.
"""

from __future__ import annotations

import os
import shutil
from pathlib import Path

import mujoco
import numpy as np

ASSETS = Path(__file__).resolve().parent / "assets"

# MuJoCo's XML parser cannot open a path containing non-ASCII characters on
# Windows (verified: "Error opening file" for this project's Chinese path).
# Mirror the assets to an ASCII location and load from there.
ASCII_MIRROR = Path(os.environ.get("PUBLIC", r"C:\Users\Public")) / "terrain_nav_assets"


def _is_ascii(path: Path) -> bool:
    try:
        str(path).encode("ascii")
        return True
    except UnicodeEncodeError:
        return False


def resolved_assets_dir() -> Path:
    global ASSETS
    if _is_ascii(ASSETS):
        return ASSETS
    src = ASSETS
    if not (ASCII_MIRROR / "mujoco" / "dobot_quad.xml").exists():
        shutil.copytree(src, ASCII_MIRROR, dirs_exist_ok=True)
    return ASCII_MIRROR


ASSETS = resolved_assets_dir()
ROBOT_XML = ASSETS / "mujoco" / "dobot_quad.xml"

# w, x, y, z — optical frame expressed in body coordinates.
CAMERA_QUAT = (0.5, 0.5, -0.5, -0.5)
CAMERA_NAME = "front_depth"

# A horizontal camera cannot see the floor closer than ~1.0 m with a 60 deg
# vertical FOV, leaving an unobserved ring around the robot that blocks all
# planning. Pitching down 15 deg moves the near edge to ~0.49 m.
CAMERA_PITCH_DEG = 15.0


def _quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ]
    )


def camera_quat(pitch_deg: float = CAMERA_PITCH_DEG) -> np.ndarray:
    th = np.deg2rad(pitch_deg)
    q_pitch = (float(np.cos(th / 2)), 0.0, float(np.sin(th / 2)), 0.0)  # about body +y
    return _quat_mul(q_pitch, CAMERA_QUAT)


def quat_to_mat(q) -> np.ndarray:
    w, x, y, z = np.asarray(q, float)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def camera_extrinsics(
    pos: tuple[float, float, float] | None = None,
    pitch_deg: float = CAMERA_PITCH_DEG,
) -> np.ndarray:
    """Full (4,4) optical-frame -> body-frame transform, INCLUDING the pitch.

    Using the unpitched OPTICAL_TO_BODY alone lifts the whole cloud by the pitch
    angle: on flat ground a floor point then lands at z = +0.23 m instead of 0,
    and the map grows phantom obstacles.
    """
    from terrain_nav.core.types import OPTICAL_TO_BODY_4

    # Three frames are involved and each attempt below got one of them wrong:
    #
    #   ROS optical (z fwd, y down, x right)  <- what backproject() produces
    #   MuJoCo camera local (-z fwd, y up)    <- what cam_quat describes
    #   body                                  <- what the map needs
    #
    #   OPTICAL_TO_BODY == R_cam_in_body(unpitched) @ diag(1,-1,-1)
    #
    # so the only missing factor when the camera is pitched is the pitch itself:
    #
    #   R_body_from_optical = R_pitch @ OPTICAL_TO_BODY
    #
    # (Applying R_cam_in_body again double-counts it; omitting OPTICAL_TO_BODY
    # drops the 180 deg flip between the two camera conventions.)
    th = np.deg2rad(pitch_deg)
    q_pitch = (float(np.cos(th / 2)), 0.0, float(np.sin(th / 2)), 0.0)
    T = np.eye(4)
    T[:3, :3] = quat_to_mat(q_pitch) @ OPTICAL_TO_BODY_4[:3, :3]
    T[:3, 3] = DEFAULT_CAMERA_POS if pos is None else pos
    return T


# Mounted at the front edge. (0.22, 0, 0.10) sits directly behind the front hip
# and sees the robot's own leg at 0.09 m; 0.38 clears it.
DEFAULT_CAMERA_POS = (0.38, 0.0, 0.10)


def _add_camera(
    trunk,
    pos: tuple[float, float, float] = DEFAULT_CAMERA_POS,
    fovy: float = 60.0,
):
    cam = trunk.add_camera()
    cam.name = CAMERA_NAME
    cam.pos = list(pos)
    cam.quat = [float(v) for v in camera_quat()]
    cam.fovy = float(fovy)
    return cam


def load_model(
    camera_pos: tuple[float, float, float] = DEFAULT_CAMERA_POS,
    fovy: float = 60.0,
    # The official deployment config uses simulation_dt = 0.005 (200 Hz).
    # MuJoCo's default 0.002 silently changes the effective control rate.
    timestep: float | None = 0.005,
) -> tuple[mujoco.MjModel, mujoco.MjData]:
    if not ROBOT_XML.exists():
        raise FileNotFoundError(f"robot xml not found: {ROBOT_XML}")

    spec = mujoco.MjSpec.from_file(str(ROBOT_XML))
    trunk = spec.body("link_trunk")
    if trunk is None:
        raise RuntimeError("link_trunk not found in the model")

    _add_camera(trunk, camera_pos, fovy)

    model = spec.compile()
    if timestep is not None:
        model.opt.timestep = float(timestep)
    data = mujoco.MjData(model)
    return model, data


def reset_to_stand(model: mujoco.MjModel, data: mujoco.MjData, xy=(0.0, 0.0), z: float = 0.50) -> None:
    mujoco.mj_resetData(model, data)
    data.qpos[0:3] = [float(xy[0]), float(xy[1]), float(z)]
    data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    mujoco.mj_forward(model, data)


class DepthCamera:
    """RGB + depth from the robot-mounted camera."""

    def __init__(self, model: mujoco.MjModel, width: int = 640, height: int = 480) -> None:
        self.model = model
        self.width = width
        self.height = height
        self._renderer = mujoco.Renderer(model, height=height, width=width)
        self._renderer.enable_depth_rendering()

    def render_depth(self, data: mujoco.MjData) -> np.ndarray:
        self._renderer.update_scene(data, camera=CAMERA_NAME)
        return np.asarray(self._renderer.render(), np.float32).copy()

    def render(self, data: mujoco.MjData) -> tuple[np.ndarray, np.ndarray]:
        self._renderer.update_scene(data, camera=CAMERA_NAME)
        depth = np.asarray(self._renderer.render(), np.float32).copy()
        self._renderer.disable_depth_rendering()
        self._renderer.update_scene(data, camera=CAMERA_NAME)
        rgb = np.asarray(self._renderer.render(), np.uint8).copy()
        self._renderer.enable_depth_rendering()
        return rgb, depth

    def intrinsics(self) -> np.ndarray:
        """Pinhole intrinsics from the vertical FOV."""
        fovy = np.deg2rad(float(self.model.cam_fovy[0]))
        fy = 0.5 * self.height / np.tan(0.5 * fovy)
        fx = fy  # square pixels
        return np.array(
            [[fx, 0.0, self.width / 2.0], [0.0, fy, self.height / 2.0], [0.0, 0.0, 1.0]],
            float,
        )

    def close(self) -> None:
        self._renderer.close()


def camera_axes_world(model: mujoco.MjModel, data: mujoco.MjData) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """World-frame camera axes after mj_forward: (right, up, view_direction)."""
    cam_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, CAMERA_NAME)
    if cam_id < 0:
        raise RuntimeError("camera not found")
    R = np.asarray(data.cam_xmat[cam_id], float).reshape(3, 3)
    right = R[:, 0]
    up = R[:, 1]
    view = -R[:, 2]  # cameras look along their own -Z
    return right, up, view
