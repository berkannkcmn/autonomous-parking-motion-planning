"""Shared interface for the whole project.

DO NOT change this file without team approval (see CLAUDE.md).

Conventions:
    * Units are SI: metres, seconds, radians (YAML scenario files use degrees for yaw).
    * A ``State`` refers to the REAR AXLE centre of the vehicle.
    * ``direction`` in a ``PathPoint`` is +1 for forward and -1 for reverse driving.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Protocol

if TYPE_CHECKING:
    from src.environment.parking_env import ParkingEnv

State = tuple[float, float, float]  # (x [m], y [m], yaw [rad])
PathPoint = tuple[float, float, float, int]  # (x, y, yaw, direction) direction: +1 fwd, -1 rev
Path = list[PathPoint]

FORWARD: int = 1
REVERSE: int = -1


class Planner(Protocol):
    """A global planner returning a kinematically feasible path or ``None`` on failure."""

    def plan(self, start: State, goal: State, env: "ParkingEnv") -> Path | None: ...


class Environment(Protocol):
    """Minimal environment interface (implemented by ``src.environment.ParkingEnv``)."""

    def is_collision(self, state: State) -> bool: ...

    def min_clearance(self, state: State) -> float: ...


class Controller(Protocol):
    """A path tracking controller returning ``(v [m/s], steer [rad])`` for one time step."""

    def step(self, state: State, ref: Path, dt: float) -> tuple[float, float]: ...
