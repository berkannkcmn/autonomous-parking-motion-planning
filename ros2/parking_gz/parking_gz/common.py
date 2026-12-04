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
