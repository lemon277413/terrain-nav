"""Frozen data contracts for terrain_nav.

Coordinate conventions: REP-103 / REP-105.
  world : x forward, y left, z up
  body  : x forward, y left, z up
  camera optical: z forward, x right, y down
Quaternions are always wxyz, scalar first.

Units: metres, radians, seconds, nanoseconds (int).

Every change here changes CONTRACT_VERSION and costs a day of integration.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import numpy as np

CONTRACT_VERSION = 3

# REP-105 optical frame -> REP-103 body frame, as a 4x4.
# Columns are the optical axes expressed in body coordinates:
#   optical z (forward) -> body +x, optical x (right) -> body -y, optical y (down) -> body -z
# This is the DEFAULT sensor-to-body transform. A calibrated mount is
# ``T_offset @ OPTICAL_TO_BODY_4``, never a bare identity -- an identity would
# silently leave the cloud in the optical frame.
OPTICAL_TO_BODY_4 = np.array(
    [
        [0.0, 0.0, 1.0, 0.0],
        [-1.0, 0.0, 0.0, 0.0],
        [0.0, -1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
)


# --------------------------------------------------------------------------- #
# Low-level / telemetry
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class RawTelemetry:
    """Raw robot telemetry, stored verbatim.

    ``pos_body`` has an UNDOCUMENTED reference frame. It is deliberately kept
    out of :class:`PoseEstimate` so that no downstream module can mistake it
    for a world-frame pose. A :class:`PoseEstimator` decides whether to use it.
    """

    stamp_ns: int
    pos_body: np.ndarray | None = None
    ori_body_rpy: np.ndarray | None = None
    vel_body: np.ndarray | None = None
    omega_body: np.ndarray | None = None
    mode: str = "unknown"
    frame_hint: str = ""


@dataclass(frozen=True)
class PoseEstimate:
    """A pose with explicit frames, uncertainty and confidence."""

    stamp_ns: int
    parent_frame: str = "world"
    child_frame: str = "body"
    position: np.ndarray = field(default_factory=lambda: np.zeros(3))  # parent frame
    quat_wxyz: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0, 0.0]))
    linear_velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))  # PARENT frame
    angular_velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))  # CHILD frame
    covariance: np.ndarray = field(default_factory=lambda: np.eye(3) * np.inf)
    confidence: float = 0.0
    source: str = "unknown"  # sdk|dead_reckoning|map_icp|fused|gt
    valid: bool = False


# --------------------------------------------------------------------------- #
# Sensors
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class SensorFrame:
    """One sensor reading with everything needed to interpret it correctly."""

    sensor_id: str
    sequence_id: int
    sensor_stamp_ns: int
    receive_stamp_ns: int
    clock_domain: str = "host_monotonic"  # host_monotonic|robot_clock|sensor_clock
    kind: str = "depth"  # depth|rgb|lidar
    encoding: str = "32FC1"  # 16UC1|32FC1|bgr8|xyz32f
    depth_scale: float = 1.0  # raw -> metres
    width: int = 0
    height: int = 0
    data: np.ndarray | None = None
    K: np.ndarray | None = None
    # Full transform from the sensor OPTICAL frame to the body frame.
    T_body_sensor: np.ndarray = field(default_factory=lambda: OPTICAL_TO_BODY_4.copy())
    min_range: float = 0.1
    max_range: float = 6.0
    per_point_stamp_ns: np.ndarray | None = None
    valid_ratio: float = 0.0


# --------------------------------------------------------------------------- #
# Map
# --------------------------------------------------------------------------- #


@dataclass
class TerrainMap:
    """2.5D elevation surface + 3D occupancy, with separate variance/freshness.

    ``measurement_var`` answers "how well did we measure this".
    ``last_update_ns`` answers "how long since we looked".
    They are never substituted for one another.
    """

    map_version: int = 0
    resolution: float = 0.05
    origin_xy: np.ndarray = field(default_factory=lambda: np.zeros(2))

    elevation: np.ndarray = field(default_factory=lambda: np.full((0, 0), np.nan, np.float32))
    measurement_var: np.ndarray = field(default_factory=lambda: np.full((0, 0), np.nan, np.float32))
    last_update_ns: np.ndarray = field(default_factory=lambda: np.zeros((0, 0), np.int64))
    hit_count: np.ndarray = field(default_factory=lambda: np.zeros((0, 0), np.uint16))
    known: np.ndarray = field(default_factory=lambda: np.zeros((0, 0), bool))

    # 3D occupancy, log-odds
    occ_resolution: float = 0.10
    occ_origin_xyz: np.ndarray = field(default_factory=lambda: np.zeros(3))
    occ_logodds: np.ndarray = field(default_factory=lambda: np.zeros((0, 0, 0), np.float32))
    occ_version: int = 0

    # Derived (recomputed from the above)
    slope_deg: np.ndarray | None = None
    step_rise: np.ndarray | None = None
    step_drop: np.ndarray | None = None
    roughness: np.ndarray | None = None
    cost: np.ndarray | None = None
    lethal: np.ndarray | None = None

    stamp_ns: int = 0

    # -- derived state ------------------------------------------------------ #

    def bump_map_version(self) -> None:
        self.map_version += 1

    def bump_occ_version(self) -> None:
        self.occ_version += 1


# --------------------------------------------------------------------------- #
# Plans and commands
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class PathPlan:
    stamp_ns: int
    plan_id: int
    map_version: int
    frame_id: str = "world"
    waypoints: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    headings: np.ndarray = field(default_factory=lambda: np.zeros(0))
    speed_limits: np.ndarray = field(default_factory=lambda: np.zeros(0))  # may be 0
    curvature: np.ndarray = field(default_factory=lambda: np.zeros(0))
    posture: np.ndarray = field(default_factory=lambda: np.zeros(0, np.int8))
    goal_xy: np.ndarray = field(default_factory=lambda: np.zeros(2))
    valid_until_ns: int = 0
    status: str = "infeasible"  # ok|partial|infeasible


@dataclass(frozen=True)
class VelocityCommand:
    stamp_ns: int
    command_id: int
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    posture: int = 0
    plan_id: int = -1
    map_version: int = -1
    ttl_ms: int = 100  # APPLICATION-LEVEL ONLY. The robot does not honour TTL.


@dataclass
class CommandExecutionStatus:
    """Mutable on purpose: it is a lifecycle record (pending -> completed)."""

    command_id: int
    submitted_ns: int
    accepted: bool = False
    started_ns: int | None = None
    finished_ns: int | None = None
    requested_duration_s: float = 0.0
    actual_duration_s: float | None = None
    outcome: str = "pending"  # pending|completed|preempted|rejected|timeout|unknown
    note: str = ""


# --------------------------------------------------------------------------- #
# Mission
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class RouteSpec:
    """Ordered gates + goal area. NOT a map."""

    waypoints_xyz: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    corridor_halfwidth: np.ndarray = field(default_factory=lambda: np.zeros(0))
    start_pose: np.ndarray = field(default_factory=lambda: np.zeros(3))  # x, y, yaw
    goal_area: dict[str, Any] = field(default_factory=dict)
    goal_heading: float | None = None
    goal_heading_tol: float = float(np.deg2rad(10.0))


# --------------------------------------------------------------------------- #
# Serialization helpers (used by the contract round-trip test)
# --------------------------------------------------------------------------- #


def _encode(value: Any) -> Any:
    if isinstance(value, np.ndarray):
        return {"__ndarray__": True, "dtype": str(value.dtype), "shape": list(value.shape), "data": value.tolist()}
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, dict):
        return {k: _encode(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_encode(v) for v in value]
    return value


def _decode(value: Any) -> Any:
    if isinstance(value, dict):
        if value.get("__ndarray__"):
            arr = np.array(value["data"], dtype=value["dtype"])
            return arr.reshape(value["shape"])
        return {k: _decode(v) for k, v in value.items()}
    if isinstance(value, list):
        return [_decode(v) for v in value]
    return value


def to_dict(obj: Any) -> dict[str, Any]:
    """Encode a contract dataclass into a JSON-safe dict."""
    out: dict[str, Any] = {"__contract_version__": CONTRACT_VERSION, "__class__": type(obj).__name__}
    for name, value in obj.__dict__.items():
        out[name] = _encode(value)
    return out


def from_dict(cls: type, payload: dict[str, Any]) -> Any:
    """Rebuild a contract dataclass from :func:`to_dict` output."""
    if payload.get("__contract_version__") != CONTRACT_VERSION:
        raise ValueError(
            f"contract version mismatch: {payload.get('__contract_version__')} != {CONTRACT_VERSION}"
        )
    kwargs = {k: _decode(v) for k, v in payload.items() if not k.startswith("__")}
    return cls(**kwargs)
