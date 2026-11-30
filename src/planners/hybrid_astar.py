"""Hybrid A* planner with Reeds-Shepp analytic expansion.

Owner: Person A. Status: STUB.

Reference: Dolgov, D., Thrun, S., Montemerlo, M., & Diebel, J. (2010).
Path planning for autonomous vehicles in unknown semi-structured environments. IJRR.

# --- Attribution template (keep if code is adapted from PythonRobotics) ---------
# Adapted from PythonRobotics: PathPlanning/HybridAStar/hybrid_a_star.py
# https://github.com/AtsushiSakai/PythonRobotics
# Copyright (c) 2016 - 2024 Atsushi Sakai and other contributors. MIT License.
# Modifications: <describe what was changed>
# --------------------------------------------------------------------------------
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from src.common.types import Path, State
from src.environment.parking_env import ParkingEnv
from src.vehicle.params import DEFAULT_PARAMS, VehicleParams


@dataclass
class HybridAStarConfig:
    xy_resolution: float = 0.2  # [m]
    yaw_resolution: float = math.radians(5.0)  # [rad]
    motion_resolution: float = 0.1  # [m] collision-check step along primitives
    n_steer: int = 5  # number of steering samples in [-max, max]
    switch_back_cost: float = 10.0  # gear change penalty
    back_cost: float = 2.0  # reverse driving multiplier
    steer_cost: float = 1.0
    steer_change_cost: float = 2.0
    max_iterations: int = 50_000


class HybridAStarPlanner:
    """Implements ``src.common.types.Planner``."""

    def __init__(
        self,
        config: HybridAStarConfig | None = None,
        params: VehicleParams = DEFAULT_PARAMS,
        seed: int | None = None,
    ) -> None:
        self.config = config or HybridAStarConfig()
        self.params = params
        self.seed = seed

    def plan(self, start: State, goal: State, env: ParkingEnv) -> Path | None:
        raise NotImplementedError("Hybrid A* is not implemented yet (Person A).")
