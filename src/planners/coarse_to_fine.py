"""Coarse-to-fine wrapper around Hybrid A*.

Owner: Person A.

The failure analysis (docs/basarisizlik_analizi.md, section 6) showed that 0.5 m motion
primitives solve the perpendicular scenarios 4-12x faster than the default 0.2 m ones,
at <= 1 % higher cost on easy/medium (12 % on hard), but cannot enter tight parallel
slots at all. This planner therefore tries a coarse Hybrid A* first and falls back to
the fine (default) configuration only if the coarse search fails.

Both stages share one overall time budget (``time_limit_s``); the coarse stage gets at
most ``coarse_time_limit_s`` of it. The output path is sampled at the fine
``motion_resolution`` in both stages (the coarse config only changes the primitive
length and the grid), so it is as dense as a plain Hybrid A* path.

Clearance gate: the coarse grid sometimes finds a path that passes much closer to the
parked cars than the fine one (parallel_medium: 6 cm vs. 21 cm), because the clearance
penalty is evaluated at primitive end poses only. A coarse path whose minimum footprint
clearance is below ``coarse_min_clearance`` is therefore not accepted: the fine stage
runs, and the coarse path is kept only as a fallback if the fine stage fails.

``last_stats`` aggregates both stages (time and expansions are summed; cost and
failure_reason come from the last stage that ran). ``last_stage`` says which stage
produced the result: "coarse", "fine" or "" (input rejected before searching).

Written for this project; not adapted from PythonRobotics.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field, replace

from src.common.types import Path, State
from src.environment.parking_env import ParkingEnv
from src.planners.hybrid_astar import HybridAStarConfig, HybridAStarPlanner, PlanStats
from src.vehicle.params import DEFAULT_PARAMS, VehicleParams

# Failure reasons for which a finer search cannot help: the input itself is invalid.
_FINAL_FAILURES = {"start_in_collision", "goal_in_collision"}


@dataclass
class CoarseToFineConfig:
    fine: HybridAStarConfig = field(default_factory=HybridAStarConfig)
    coarse_step_length: float = 0.5  # [m]
    coarse_xy_resolution: float = 0.25  # [m]
    coarse_yaw_resolution: float = math.radians(5.0)  # [rad]
    coarse_time_limit_s: float = 3.0  # cap for the coarse stage
    # [m] reject coarse paths closer than this to obstacles (None: accept any);
    # default = half of the fine planner's clearance_safe_dist (0.3 m)
    coarse_min_clearance: float | None = 0.15
    time_limit_s: float | None = 30.0  # overall budget (both stages)

    def coarse(self) -> HybridAStarConfig:
        return replace(
            self.fine,
            step_length=self.coarse_step_length,
            xy_resolution=self.coarse_xy_resolution,
            yaw_resolution=self.coarse_yaw_resolution,
        )


class CoarseToFinePlanner:
    """Implements ``src.common.types.Planner``. Deterministic (``seed`` is unused)."""

    def __init__(
        self,
        config: CoarseToFineConfig | None = None,
        params: VehicleParams = DEFAULT_PARAMS,
        seed: int | None = None,
    ) -> None:
        self.config = config or CoarseToFineConfig()
        self.params = params
        self.seed = seed
        self.last_stats = PlanStats()
        self.last_stage = ""

    def plan(self, start: State, goal: State, env: ParkingEnv) -> Path | None:
        cfg = self.config
        t0 = time.perf_counter()
        total = cfg.time_limit_s
        stats = PlanStats()
        self.last_stats = stats
        self.last_stage = ""

        coarse_limit = cfg.coarse_time_limit_s if total is None else min(cfg.coarse_time_limit_s, total)
        coarse = HybridAStarPlanner(replace(cfg.coarse(), time_limit_s=coarse_limit), self.params, self.seed)
        coarse_path = coarse.plan(start, goal, env)
        coarse_cost = coarse.last_stats.cost
        self._accumulate(stats, coarse.last_stats)
        if coarse_path is None and coarse.last_stats.failure_reason in _FINAL_FAILURES:
            return self._finish(stats, None, t0)
        if coarse_path is not None and self._clear_enough(coarse_path, env):
            self.last_stage = "coarse"
            return self._finish(stats, coarse_path, t0)

        remaining = None if total is None else total - (time.perf_counter() - t0)
        if remaining is not None and remaining <= 0.0:
            path = None
            stats.failure_reason = "timeout"
        else:
            fine = HybridAStarPlanner(replace(cfg.fine, time_limit_s=remaining), self.params, self.seed)
            path = fine.plan(start, goal, env)
            self._accumulate(stats, fine.last_stats)
            self.last_stage = "fine"
        if path is None and coarse_path is not None:  # fine failed: too-close path beats none
            stats.cost = coarse_cost
            self.last_stage = "coarse"
            return self._finish(stats, coarse_path, t0)
        return self._finish(stats, path, t0)

    def _clear_enough(self, path: Path, env: ParkingEnv) -> bool:
        limit = self.config.coarse_min_clearance
        if limit is None:
            return True
        return all(env.min_clearance(p[:3]) >= limit for p in path)

    @staticmethod
    def _accumulate(total: PlanStats, part: PlanStats) -> None:
        total.expansions += part.expansions
        total.analytic_attempts += part.analytic_attempts
        total.cost = part.cost
        total.failure_reason = part.failure_reason

    def _finish(self, stats: PlanStats, path: Path | None, t0: float) -> Path | None:
        stats.time_ms = (time.perf_counter() - t0) * 1000.0
        stats.success = path is not None
        if stats.success:
            stats.failure_reason = ""
        return path
