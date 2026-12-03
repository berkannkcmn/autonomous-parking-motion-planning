"""RRT* planner with Reeds-Shepp steering.

Owner: Person B. Status: STUB.

Reference: Karaman, S., & Frazzoli, E. (2011). Sampling-based algorithms for
optimal motion planning. IJRR, 30(7).

# --- Attribution template (keep if code is adapted from PythonRobotics) ---------
# Adapted from PythonRobotics: PathPlanning/RRTStarReedsShepp/rrt_star_reeds_shepp.py
# https://github.com/AtsushiSakai/PythonRobotics
# Copyright (c) 2016 - 2024 Atsushi Sakai and other contributors. MIT License.
# Modifications: <describe what was changed>
# --------------------------------------------------------------------------------
"""

from __future__ import annotations

from dataclasses import dataclass

from src.common.types import Path, State
from src.environment.parking_env import ParkingEnv
from src.vehicle.params import DEFAULT_PARAMS, VehicleParams


@dataclass
class RRTStarConfig:
    max_iterations: int = 3000
    goal_sample_rate: float = 0.1  # probability of sampling the goal
    connect_circle_dist: float = 10.0  # rewiring radius constant [m]
    step_size: float = 0.1  # [m] Reeds-Shepp sampling step
    time_limit_s: float | None = None  # optional wall-clock limit


class RRTStarPlanner:
    """Implements ``src.common.types.Planner``. Uses ``seed`` for reproducible sampling."""

    def __init__(
        self,
        config: RRTStarConfig | None = None,
        params: VehicleParams = DEFAULT_PARAMS,
        seed: int | None = None,
    ) -> None:
        self.config = config or RRTStarConfig()
        self.params = params
        self.seed = seed

    def plan(self, start: State, goal: State, env: ParkingEnv) -> Path | None:
        raise NotImplementedError("RRT* is not implemented yet (Person B).")
