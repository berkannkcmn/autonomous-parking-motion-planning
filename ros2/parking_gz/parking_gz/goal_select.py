"""Choose between nose-in and tail-in parking for the same slot.

A scenario's goal is one pose (rear axle). The other way into the same slot keeps the car's
centre and flips the heading by 180 deg. With ``goal_mode: auto`` both are planned and the
cheaper path wins: cost = path length + GEAR_PENALTY per gear change. If one goal collides or
has no path, the other is used. Each option gets at most OPTION_TIME_LIMIT s of planning, so
trying two options cannot make the car wait 2 x the planner's own limit (30 s). Used by the
Gazebo node and by the 2D baseline in random_eval, so both make the same choice.
"""

from __future__ import annotations

import math
import time
from contextlib import contextmanager
from dataclasses import dataclass, is_dataclass, replace

GEAR_PENALTY = 3.0  # [m] per gear change (a stop + direction change costs about as much as 3 m of driving)
# [s] planning budget per option when both are tried (worst case ~2 x 10 s, not 2 x 30 s).
# Was 5 s; a re-plan from mid-aisle after a late-seen low obstacle needed 5.9 s even on the
# true world (hard case low/angled/2) -> "no path". 10 s accepted (2026-12-05).
OPTION_TIME_LIMIT = 10.0
ALT_BUDGET_FACTOR, ALT_BUDGET_MIN = 2.0, 1.0  # budget of the alternative once one option has a path


def refine_shift(ahead: float, behind: float, clear_min: float = 0.30, imbalance: float = 0.20,
                 max_shift: float = 1.0) -> float:
    """Shift [m] of the goal along the refining axis (+ = towards "ahead") from the measured free
    gaps ahead of / behind its footprint (inf = none seen). Zero when both sides keep clear_min
    or the gaps differ by less than ``imbalance`` (a narrow but centred spot); otherwise the goal
    moves to the middle of the gap, or -- one neighbour only -- just clear of it (clear_min + 0.1)."""
    if min(ahead, behind) >= clear_min or abs(ahead - behind) < imbalance:
        return 0.0
    if math.isinf(ahead) or math.isinf(behind):
        shift = -(clear_min + 0.1 - ahead) if math.isinf(behind) else clear_min + 0.1 - behind
    else:
        shift = (ahead - behind) / 2
    return max(-max_shift, min(max_shift, shift))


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


@contextmanager
def _time_limited(planner, limit: float | None):
    """Cap ``planner.config.time_limit_s`` at ``limit`` (the repo's planners keep their
    settings in a dataclass ``config``) and restore the original afterwards."""
    cfg = getattr(planner, "config", None)
    if limit is None or cfg is None or not is_dataclass(cfg) or not hasattr(cfg, "time_limit_s"):
        yield
        return
    current = cfg.time_limit_s
    planner.config = replace(cfg, time_limit_s=limit if current is None else min(current, limit))
    try:
        yield
    finally:
        planner.config = cfg


def _plan_one(planner, start, g, env, limit, smooth):
    """(path or None, failure reason, ms) of one option."""
    t0 = time.perf_counter()
    with _time_limited(planner, limit):
        path = planner.plan(start, g, env)
    if path is not None and smooth is not None:
        path = smooth(path, env)
    why = "" if path is not None else (getattr(getattr(planner, "last_stats", None), "failure_reason", "")
                                        or "no path")
    return path, why, (time.perf_counter() - t0) * 1000.0


def _plan_parallel(planner, start, todo, env, limit, smooth):
    """Plan every (label, goal) of ``todo`` at the same time, one forked process each (the planners
    are pure Python: threads would share one core). Once an option has a path, the others get
    ALT_BUDGET_FACTOR x its time (>= ALT_BUDGET_MIN s) counted from the start, then are stopped --
    the same budget rule as the sequential version, but the times overlap instead of adding up.
    Returns {label: (path, reason, ms)}."""
    import multiprocessing as mp
    import os
    from multiprocessing.connection import wait

    ctx = mp.get_context("fork")  # the child has every module loaded already: starts in ~10 ms

    def child(conn, g):
        try:
            conn.send(_plan_one(planner, start, g, env, limit, smooth))
        except BaseException as e:  # noqa: BLE001 -- report, never raise in a forked child
            conn.send((None, f"planner error: {e!r}", 0.0))
        finally:
            conn.close()
            os._exit(0)  # no atexit / ROS shutdown hooks of the parent in the child

    t0 = time.perf_counter()
    procs = {}
    for label, g in todo:
        rx, tx = ctx.Pipe(duplex=False)
        p = ctx.Process(target=child, args=(tx, g), daemon=True)
        p.start()
        tx.close()
        procs[rx] = (label, p)
    results, deadline = {}, t0 + limit + 2.0  # hard stop: the planners' own limit + slack
    while len(results) < len(procs):
        left = deadline - time.perf_counter()
        if left <= 0:
            break
        for rx in wait([rx for rx in procs if procs[rx][0] not in results], timeout=left):
            label = procs[rx][0]
            try:
                results[label] = rx.recv()
            except EOFError:
                results[label] = (None, "planner process died", (time.perf_counter() - t0) * 1000.0)
            if results[label][0] is not None:  # a path: the others only get the alternative budget
                alt = max(ALT_BUDGET_MIN, ALT_BUDGET_FACTOR * results[label][2] / 1000.0)
                deadline = min(deadline, t0 + min(limit, alt))
    ms_now = (time.perf_counter() - t0) * 1000.0
    for rx, (label, p) in procs.items():
        if label not in results:
            results[label] = (None, "timeout", ms_now)
        if p.is_alive():
            p.terminate()
        p.join(timeout=1.0)
        rx.close()
    return results


def plan_best(planner, start, goal, env, labels: tuple[str, str], auto: bool, smooth=None, M=None,
              option_time_limit: float | None = OPTION_TIME_LIMIT, first: str | None = None,
              parallel: bool = False) -> tuple[Option | None, list[Option]]:
    """Plan to ``goal`` (labels[0]) and, if ``auto``, to the flipped goal (labels[1]).
    With ``auto`` each option gets at most ``option_time_limit`` s (an option that times out
    counts as "no path"), and once one option has a path the next only gets
    ALT_BUDGET_FACTOR x that option's time (>= ALT_BUDGET_MIN s); with one option the planner
    keeps its own limit. ``first``: the label to try first -- the budget rule only saves time
    when the option that is found quickly comes first (a re-plan passes the one chosen last).
    ``parallel`` (with ``auto``): both options at the same time in two processes (see
    _plan_parallel); the reported ms of each option is its own planning time.
    Returns (best option or None, all options)."""
    if M is None:
        from src.metrics import metrics as M  # noqa: N812
    candidates = [(labels[0], goal)]
    if auto:
        candidates.append((labels[1], flipped_goal(goal, env.params.center_offset)))
        if first == labels[1]:
            candidates.reverse()
    limit = option_time_limit if auto else None
    if parallel and auto and limit is not None:
        free = [(lb, g) for lb, g in candidates if not env.is_collision(g)]
        res = _plan_parallel(planner, start, free, env, limit, smooth) if free else {}
        options = []
        for label, g in candidates:
            if label not in res:
                options.append(Option(label, g, None, 0.0, math.inf, "goal in collision"))
                continue
            path, why, ms = res[label]
            if path is None:
                options.append(Option(label, g, None, ms, math.inf, why))
            else:
                options.append(Option(label, g, path, ms, M.path_length(path) + GEAR_PENALTY * M.gear_changes(path)))
        feasible = [o for o in options if o.path is not None]
        return (min(feasible, key=lambda o: o.cost) if feasible else None), options
    options = []
    for label, g in candidates:
        if env.is_collision(g):
            options.append(Option(label, g, None, 0.0, math.inf, "goal in collision"))
            continue
        found = [o for o in options if o.path is not None]
        if limit is not None and found:
            # an option already has a path: the alternative only gets ALT_BUDGET_FACTOR x its time
            # (>= ALT_BUDGET_MIN s). In lidar runs the first option took 0.1-1.4 s while the
            # alternative ran 3-10 s and was never chosen -- the car stood still meanwhile.
            limit = min(option_time_limit, max(ALT_BUDGET_MIN, ALT_BUDGET_FACTOR * found[0].ms / 1000.0))
        t0 = time.perf_counter()
        with _time_limited(planner, limit):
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
