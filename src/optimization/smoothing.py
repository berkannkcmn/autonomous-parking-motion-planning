"""Path smoothing for planner output (applied per forward/reverse segment).

Owner: Person B. Status: STUB.

Idea (Dolgov et al., 2010): minimise smoothness + obstacle + curvature terms with
gradient descent while keeping gear-change points and the goal pose fixed.
"""

from __future__ import annotations

from src.common.types import Path
from src.environment.parking_env import ParkingEnv


def split_by_direction(path: Path) -> list[Path]:
    """Split a path into consecutive segments with constant ``direction``."""
    raise NotImplementedError("split_by_direction is not implemented yet (Person B).")


def smooth_path(path: Path, env: ParkingEnv, iterations: int = 200) -> Path:
    """Return a smoothed, still collision-free path with the same gear-change points."""
    raise NotImplementedError("Path smoothing is not implemented yet (Person B).")
