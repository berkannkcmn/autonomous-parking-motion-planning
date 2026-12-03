"""Reeds-Shepp curves (shortest paths for a car that can drive forward and backward).

Owner: Person A. Status: STUB.

Reference: Reeds, J. A., & Shepp, L. A. (1990). Optimal paths for a car that goes
both forwards and backwards. Pacific Journal of Mathematics, 145(2).

# --- Attribution template (keep if code is adapted from PythonRobotics) ---------
# Adapted from PythonRobotics: PathPlanning/ReedsSheppPath/reeds_shepp_path_planning.py
# https://github.com/AtsushiSakai/PythonRobotics
# Copyright (c) 2016 - 2024 Atsushi Sakai and other contributors. MIT License.
# Modifications: <describe what was changed>
# --------------------------------------------------------------------------------
"""

from __future__ import annotations

from src.common.types import Path, State


def reeds_shepp_path(
    start: State,
    goal: State,
    max_curvature: float,
    step_size: float = 0.1,
) -> Path | None:
    """Return the shortest obstacle-free-agnostic Reeds-Shepp path, sampled every ``step_size`` m.

    Each returned PathPoint carries ``direction`` (+1 forward / -1 reverse).
    Collision checking is NOT done here (caller's responsibility).
    """
    raise NotImplementedError("Reeds-Shepp path generation is not implemented yet (Person A).")


def reeds_shepp_length(start: State, goal: State, max_curvature: float) -> float:
    """Length [m] of the shortest Reeds-Shepp path (used as Hybrid A* heuristic / RRT* cost)."""
    raise NotImplementedError("Reeds-Shepp length is not implemented yet (Person A).")
