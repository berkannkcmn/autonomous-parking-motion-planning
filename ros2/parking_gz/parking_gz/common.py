"""Shared helpers: locating the planning repo and the Gazebo vehicle geometry.

The planning code is the ``autonomous-parking-motion-planning`` repo; this package imports it
as a library and never modifies it. The repo root is, in order: ``$PARKING_REPO``, the repo
this package sits in (``<repo>/ros2/parking_gz``, colcon ``--symlink-install``), or
``~/autonomous-parking-motion-planning``.
"""

from __future__ import annotations

import math
import os
import sys
from dataclasses import dataclass
from pathlib import Path

DEFAULT_REPO = Path.home() / "autonomous-parking-motion-planning"


def _enclosing_repo() -> Path | None:
    """<repo>/ros2/parking_gz/parking_gz/common.py -> <repo> (works with --symlink-install)."""
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / "src" / "common" / "types.py").exists() and (parent / "ros2").is_dir():
            return parent
    return None


def add_repo_to_path(repo: str | os.PathLike | None = None) -> Path:
    """Make ``src.*`` of the planning repo importable and return the repo root."""
    root = Path(repo or os.environ.get("PARKING_REPO") or _enclosing_repo() or DEFAULT_REPO).expanduser().resolve()
    if not (root / "src" / "common" / "types.py").exists():
        raise FileNotFoundError(f"planning repo not found at {root} (set PARKING_REPO)")
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    return root


@dataclass(frozen=True)
class GzVehicleGeometry:
    """Gazebo-only quantities that the 2D kinematic model does not need.

    Body dimensions and steering limits always come from the repo's ``VehicleParams``.
    """

    track: float = 1.55  # wheel separation [m]
    wheel_radius: float = 0.3127  # [m] (Prius Hybrid mesh)
    wheel_width: float = 0.22  # [m]
    body_mass: float = 1500.0  # [kg]
    wheel_mass: float = 20.0  # [kg]


GZ_GEOMETRY = GzVehicleGeometry()


@dataclass(frozen=True)
class LidarSpec:
    """Roof lidar of the ego car (32 channels, 360 deg; similar to an Ouster OS1-32 wide).

    The vertical field of view looks further down (-30 deg) than a VLP-16 (+-15 deg): with the
    sensor at 1.9 m, the lowest beam still hits a 1.5 m high car body 1 m away, which matters
    next to a parked car. Mounted on a roof rack in the middle of the Prius roof (the roof spans
    0.07-1.60 m ahead of the rear axle). Shared by world_gen (SDF sensor + rack), lidar_mapper
    (extrinsics, ego filter) and lidar_obstacles (blind ring around the sensor).
    """

    x: float = 0.84  # ahead of the rear axle [m] (middle of the roof)
    height: float = 1.9  # above the ground [m]
    channels: int = 32
    h_samples: int = 720  # 0.5 deg
    v_min_deg: float = -30.0
    v_max_deg: float = 10.0
    range_min: float = 0.5
    range_max: float = 30.0
    rate: float = 10.0  # [Hz]
    noise_std: float = 0.02  # [m] (2 cm: typical range precision of automotive lidars)
    r10: float = 45.0  # [m] detection range on a 10 % reflective target at normal incidence (OS1-32 class)
    topic: str = "/ego/lidar"  # gz publishes LaserScan here and PointCloudPacked on <topic>/points


LIDAR = LidarSpec()


@dataclass(frozen=True)
class CornerLidarSpec:
    """Short-range near-field lidar at a bumper corner (fl / fr / rl / rr), like the perimeter
    lidars of robotaxis (Ouster OS0 / Hesai QT class: wide vertical field of view, ~15-20 m).

    The four cover what the roof lidar cannot see: its blind ring (~2.9 m around the roof
    sensor, where even the lowest beam passes above 0.25 m) reaches past the bumpers. Each looks
    diagonally outwards (45 deg off the car axis), 120 deg wide, -45..+15 deg vertically: two
    neighbours overlap at the bumper centre and the side, and the blind ring is only ~0.3 m.
    Mounted at the corner of the body's bounding box (the Prius corners are rounded, so the
    sensor sits just outside the body).
    """

    name: str  # "fl" | "fr" | "rl" | "rr"
    height: float = 0.55
    channels: int = 16
    h_samples: int = 240  # 0.5 deg over 120 deg
    h_fov_deg: float = 120.0
    v_min_deg: float = -45.0
    v_max_deg: float = 15.0
    range_min: float = 0.1
    range_max: float = 15.0
    rate: float = 10.0
    noise_std: float = 0.02  # [m] (2 cm: typical range precision)
    r10: float = 15.0  # [m] detection range on a 10 % reflective target at normal incidence

    @property
    def topic(self) -> str:
        return f"/ego/lidar_{self.name}"

    @property
    def front(self) -> bool:
        return self.name[0] == "f"

    @property
    def left(self) -> bool:
        return self.name[1] == "l"

    @property
    def yaw(self) -> float:
        """Viewing direction in the vehicle frame: 45 deg outwards from the car axis."""
        return math.radians((45.0 if self.front else 135.0) * (1 if self.left else -1))

    def x(self, params) -> float:
        """Position ahead of the rear axle for the repo's VehicleParams."""
        return params.rear_to_front if self.front else -params.rear_overhang

    def y(self, params) -> float:
        return (params.width / 2) * (1 if self.left else -1)


CORNER_LIDARS = tuple(CornerLidarSpec(n) for n in ("fl", "fr", "rl", "rr"))


def ackermann_commands(v: float, steer: float, wheelbase: float, g: GzVehicleGeometry = GZ_GEOMETRY
                       ) -> tuple[float, float, float, float]:
    """Bicycle-model command -> (steer_left, steer_right [rad], omega_rear_left, omega_rear_right [rad/s]).

    ``steer`` is the virtual centre-wheel angle of the bicycle model (positive = left).
    The inner front wheel turns more (Ackermann), the inner rear wheel spins slower.
    """
    t = math.tan(steer)
    half = g.track / 2.0
    if abs(t) < 1e-9:
        steer_l = steer_r = 0.0
        k_l = k_r = 1.0
    else:
        steer_l = math.atan(wheelbase * t / (wheelbase - half * t))
        steer_r = math.atan(wheelbase * t / (wheelbase + half * t))
        curvature = t / wheelbase  # of the rear-axle centre
        k_l = 1.0 - half * curvature
        k_r = 1.0 + half * curvature
    w = v / g.wheel_radius
    return steer_l, steer_r, w * k_l, w * k_r
