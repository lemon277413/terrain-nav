"""ONNX locomotion policy driving the official Dobot model in MuJoCo.

Mirrors ``deploy_mujoco/deploy_dobot.py``: PD torque control at the physics rate
(200 Hz) and policy inference every ``control_decimation`` steps (50 Hz).

Observation (48):
    [0:3]   body-frame linear velocity   * lin_vel_scale
    [3:6]   body-frame angular velocity  * ang_vel_scale
    [6:9]   gravity in the body frame
    [9:12]  velocity command             (scaled)
    [12:24] joint positions - default     (train order)
    [24:36] joint velocities             * dof_vel_scale
    [36:48] previous action

The joint order in the model happens to equal the training order, verified by
listing the joints:
    FL_abad, FL_thigh, FL_calf, FR_abad, ..., RR_calf
Actuators ``mt00..mt11`` map 1:1 onto those joints.
"""

from __future__ import annotations

import shutil
from pathlib import Path

import mujoco
import numpy as np
import onnxruntime as ort

from terrain_nav.adapters.sim_mujoco.model import ASCII_MIRROR, _is_ascii

DEFAULT_ANGLES = np.array(
    [
        0.0, 0.84, -1.30,
        0.0, 0.84, -1.30,
        0.0, 0.75, -1.22,
        0.0, 0.75, -1.22,
    ],
    float,
)
TAU_LIMIT = np.array([23, 23, 55] * 4, float)

KP = 10.0
KD = 1.0
ACTION_SCALE = 0.25
LIN_VEL_SCALE = 1.0
ANG_VEL_SCALE = 0.25
DOF_VEL_SCALE = 0.05
CLIP_OBS = 100.0
CLIP_ACTIONS = 100.0
CONTROL_DECIMATION = 4
INIT_BASE_HEIGHT = 0.37

POLICY_SRC = Path(__file__).resolve().parent / "policies" / "policy_1.onnx"


def policy_path() -> Path:
    if _is_ascii(POLICY_SRC):
        return POLICY_SRC
    dst = ASCII_MIRROR / "policy_1.onnx"
    if not dst.exists():
        ASCII_MIRROR.mkdir(parents=True, exist_ok=True)
        shutil.copy2(POLICY_SRC, dst)
    return dst


def quat_to_matrix(quat_wxyz: np.ndarray) -> np.ndarray:
    w, x, y, z = np.asarray(quat_wxyz, float)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def reset_for_policy(model: mujoco.MjModel, data: mujoco.MjData, xy=(0.0, 0.0)) -> None:
    mujoco.mj_resetData(model, data)
    data.qpos[0:3] = [float(xy[0]), float(xy[1]), INIT_BASE_HEIGHT]
    data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    data.qpos[7:19] = DEFAULT_ANGLES
    mujoco.mj_forward(model, data)


class PolicyController:
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, policy: Path | None = None) -> None:
        self.model = model
        self.data = data
        path = policy or policy_path()
        self.session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
        self._in = self.session.get_inputs()[0].name
        self._out = self.session.get_outputs()[0].name
        self.command = np.zeros(3)
        self.previous_action = np.zeros(12, np.float32)
        self._state = "standing"

    # -- command ------------------------------------------------------------ #

    def set_command(self, vx: float, vy: float, wz: float) -> None:
        self.command = np.array([vx, vy, wz], float)

    # -- observation -------------------------------------------------------- #

    def observation(self) -> np.ndarray:
        d = self.data
        R = quat_to_matrix(d.qpos[3:7])
        lin_world = np.asarray(d.qvel[0:3], float)
        lin_body = R.T @ lin_world
        ang_body = np.asarray(d.qvel[3:6], float)
        gravity_body = R.T @ np.array([0.0, 0.0, -1.0])

        qj = np.asarray(d.qpos[7:19], float) - DEFAULT_ANGLES
        dqj = np.asarray(d.qvel[6:18], float)

        obs = np.zeros(48, np.float32)
        obs[0:3] = lin_body * LIN_VEL_SCALE
        obs[3:6] = ang_body * ANG_VEL_SCALE
        obs[6:9] = gravity_body
        obs[9:12] = self.command * np.array([LIN_VEL_SCALE, LIN_VEL_SCALE, ANG_VEL_SCALE])
        obs[12:24] = qj
        obs[24:36] = dqj * DOF_VEL_SCALE
        obs[36:48] = self.previous_action
        return np.clip(obs, -CLIP_OBS, CLIP_OBS)

    # -- control ------------------------------------------------------------ #

    def policy_action(self) -> np.ndarray:
        obs = self.observation().reshape(1, 48)
        raw = self.session.run([self._out], {self._in: obs})[0].squeeze()
        action = np.clip(raw, -CLIP_ACTIONS, CLIP_ACTIONS).astype(np.float32)
        self.previous_action = action
        return action

    def pd_torque(self, action: np.ndarray) -> np.ndarray:
        target = action * ACTION_SCALE + DEFAULT_ANGLES
        q = np.asarray(self.data.qpos[7:19], float)
        dq = np.asarray(self.data.qvel[6:18], float)
        tau = KP * (target - q) - KD * dq
        return np.clip(tau, -TAU_LIMIT, TAU_LIMIT)

    def step(self, decimation: int = CONTROL_DECIMATION) -> None:
        action = self.policy_action()
        for _ in range(decimation):
            self.data.ctrl[:] = self.pd_torque(action)
            mujoco.mj_step(self.model, self.data)

    # -- reporting ---------------------------------------------------------- #

    def base_xy(self) -> np.ndarray:
        return np.asarray(self.data.qpos[0:2], float).copy()

    def base_height(self) -> float:
        return float(self.data.qpos[2])

    def tilt_deg(self) -> float:
        R = quat_to_matrix(self.data.qpos[3:7])
        up = R[:, 2]
        return float(np.degrees(np.arccos(np.clip(up[2], -1.0, 1.0))))
