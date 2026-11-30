"""Pure Pursuit path tracking controller with forward/reverse segments.

Owner: Person C. Status: STUB.

Behaviour to implement:
    * Split the reference path into constant-direction segments.
    * Track the active segment with a lookahead point; for reverse segments use v < 0
      and the mirrored geometry (see Snider, 2009).
    * At a gear change: decelerate to v = 0 near the segment end, then switch direction.
    * Respect ``params.max_speed`` and ``params.max_steer``.

# --- Attribution template (keep if code is adapted from PythonRobotics) ---------
# Adapted from PythonRobotics: PathTracking/pure_pursuit/pure_pursuit.py
# https://github.com/AtsushiSakai/PythonRobotics
# Copyright (c) 2016 - 2024 Atsushi Sakai and other contributors. MIT License.
# Modifications: <describe what was changed>
# --------------------------------------------------------------------------------
"""

from __future__ import annotations

from dataclasses import dataclass

from src.common.types import Path, State
from src.vehicle.params import DEFAULT_PARAMS, VehicleParams


@dataclass
class PurePursuitConfig:
    lookahead_base: float = 1.0  # [m]
    lookahead_gain: float = 0.3  # [s] lookahead = base + gain * |v|
    target_speed: float = 1.0  # [m/s]
    goal_tolerance: float = 0.1  # [m]
    stop_tolerance: float = 0.15  # [m] distance to segment end that triggers gear change


class PurePursuitController:
    """Implements ``src.common.types.Controller``."""

    def __init__(
        self, config: PurePursuitConfig | None = None, params: VehicleParams = DEFAULT_PARAMS
    ) -> None:
        self.config = config or PurePursuitConfig()
        self.params = params

    def reset(self) -> None:
        """Reset internal state (active segment index, etc.) before a new run."""
        raise NotImplementedError("Pure Pursuit is not implemented yet (Person C).")

    def step(self, state: State, ref: Path, dt: float) -> tuple[float, float]:
        raise NotImplementedError("Pure Pursuit is not implemented yet (Person C).")

    def is_finished(self, state: State, ref: Path) -> bool:
        """True when the last segment end has been reached within ``goal_tolerance``."""
        raise NotImplementedError("Pure Pursuit is not implemented yet (Person C).")
