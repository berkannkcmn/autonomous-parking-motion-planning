"""Evaluation metrics for one planning + tracking run.

Status: STUB (Person B uses these for the comparison analysis; Person C fills them
from run_experiments.py).
"""

from __future__ import annotations

from dataclasses import asdict, dataclass

from src.common.types import Path, State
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
    raise NotImplementedError


def gear_changes(path: Path) -> int:
    raise NotImplementedError


def min_clearance_along(path: Path, env: ParkingEnv) -> float:
    raise NotImplementedError


def final_errors(final_state: State, goal: State) -> tuple[float, float]:
    """Return (position error [m], heading error [deg])."""
    raise NotImplementedError


def rms_tracking_error(driven: list[State], reference: Path) -> float:
    """RMS of the lateral distance from each driven pose to the closest reference point [m]."""
    raise NotImplementedError
