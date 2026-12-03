"""Evaluation metrics for one planning + tracking run.

Person B uses these for the comparison analysis; ``simulation/run_experiments.py``
fills them. Clearances are measured with the REAL (non-inflated) footprint.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import numpy as np

from src.common.types import Path, State
from src.common.utils import wrap_angle
from src.environment.parking_env import ParkingEnv


@dataclass
class RunMetrics:
    scenario: str
    planner: str
    seed: int
    success: bool  # planned AND tracked AND within goal tolerance AND no collision
    final_position_error_m: float | None = None
    final_heading_error_deg: float | None = None
    gear_changes: int | None = None
    path_length_m: float | None = None
    min_clearance_m: float | None = None
    planning_time_ms: float | None = None
    rms_tracking_error_m: float | None = None
    n_replans: int | None = None  # dynamic scenarios (ExecutionResult.n_replans)
    replanning_time_ms: float | None = None  # total planning time of re-plans
    failure_reason: str = ""  # e.g. "no_path", "timeout", "collision", "goal_not_reached"

    def to_dict(self) -> dict:
        return asdict(self)


def path_length(path: Path) -> float:
    """Driven arc length [m] (forward and reverse both count positive)."""
    if len(path) < 2:
        return 0.0
    xy = np.array([p[:2] for p in path], dtype=float)
    return float(np.sum(np.hypot(*np.diff(xy, axis=0).T)))


def gear_changes(path: Path) -> int:
    """Number of direction switches (forward <-> reverse) along the path."""
    return sum(1 for a, b in zip(path, path[1:]) if a[3] != b[3])


def min_clearance_along(path: Path, env: ParkingEnv) -> float:
    """Smallest footprint-to-obstacle distance [m] over all poses (0 = contact)."""
    if not path:
        return math.nan
    return min(env.min_clearance((p[0], p[1], p[2])) for p in path)


def final_errors(final_state: State, goal: State) -> tuple[float, float]:
    """Return (position error [m], heading error [deg])."""
    pos = math.hypot(final_state[0] - goal[0], final_state[1] - goal[1])
    return pos, math.degrees(abs(wrap_angle(final_state[2] - goal[2])))


def rms_tracking_error(driven: list[State], reference: Path) -> float:
    """RMS of the lateral distance from each driven pose to the closest reference point [m].

    The reference is densely sampled (~0.1 m), so the point distance approximates the
    lateral error to within a few millimetres.
    """
    if not driven or not reference:
        return math.nan
    ref = np.array([p[:2] for p in reference], dtype=float)
    d = np.array([p[:2] for p in driven], dtype=float)
    dist = np.empty(len(d))
    for start in range(0, len(d), 512):  # chunked to bound memory
        block = d[start:start + 512]
        diff = block[:, None, :] - ref[None, :, :]
        dist[start:start + 512] = np.sqrt(np.min(np.sum(diff * diff, axis=2), axis=1))
    return float(np.sqrt(np.mean(dist * dist)))
