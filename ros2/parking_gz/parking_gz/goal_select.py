"""Choose between nose-in and tail-in parking for the same slot.

A scenario's goal is one pose (rear axle). The other way into the same slot keeps the car's
centre and flips the heading by 180 deg. With ``goal_mode: auto`` both are planned and the
cheaper path wins: cost = path length + GEAR_PENALTY per gear change. If one goal collides or
has no path, the other is used. Used by the Gazebo node and by the 2D baseline in random_eval,
so both make the same choice.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

GEAR_PENALTY = 3.0  # [m] per gear change (a stop + direction change costs about as much as 3 m of driving)


def flipped_goal(goal: tuple[float, float, float], center_offset: float) -> tuple[float, float, float]:
    """Same slot, opposite heading: keep the body centre, flip the yaw."""
    x, y, yaw = goal
    cx, cy = x + center_offset * math.cos(yaw), y + center_offset * math.sin(yaw)
    yaw2 = math.atan2(math.sin(yaw + math.pi), math.cos(yaw + math.pi))
    return cx - center_offset * math.cos(yaw2), cy - center_offset * math.sin(yaw2), yaw2


@dataclass
class Option:
    label: str
    goal: tuple[float, float, float]
    path: list | None
    ms: float
    cost: float
    reason: str = ""


def plan_best(planner, start, goal, env, labels: tuple[str, str], auto: bool, smooth=None, M=None) -> tuple[Option | None, list[Option]]:
    """Plan to ``goal`` (labels[0]) and, if ``auto``, to the flipped goal (labels[1]).
    Returns (best option or None, all options)."""
    if M is None:
        from src.metrics import metrics as M  # noqa: N812
    candidates = [(labels[0], goal)]
    if auto:
        candidates.append((labels[1], flipped_goal(goal, env.params.center_offset)))
    options = []
    for label, g in candidates:
        if env.is_collision(g):
            options.append(Option(label, g, None, 0.0, math.inf, "goal in collision"))
            continue
        t0 = time.perf_counter()
        path = planner.plan(start, g, env)
        if path is not None and smooth is not None:
            path = smooth(path, env)
        ms = (time.perf_counter() - t0) * 1000.0
        if path is None:
            why = getattr(getattr(planner, "last_stats", None), "failure_reason", "") or "no path"
            options.append(Option(label, g, None, ms, math.inf, why))
        else:
            options.append(Option(label, g, path, ms, M.path_length(path) + GEAR_PENALTY * M.gear_changes(path)))
    feasible = [o for o in options if o.path is not None]
    return (min(feasible, key=lambda o: o.cost) if feasible else None), options


def describe(options: list[Option]) -> str:
    return "; ".join(f"{o.label}: " + (f"cost {o.cost:.1f} ({o.ms:.0f} ms)" if o.path is not None else o.reason)
                     for o in options)
