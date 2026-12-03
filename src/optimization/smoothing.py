"""Path smoothing for planner output: Reeds-Shepp shortcutting.

Owner: Person B (implemented by Person A).

Method: greedy shortcutting with Reeds-Shepp (RS) curves. Anchor poses are taken along
the path (every ``anchor_spacing`` metres, plus every gear-change pose and the end).
From the current anchor, the FARTHEST later anchor that can be reached by a cheaper,
collision-free RS curve replaces the path in between; otherwise the original path is
kept up to the next anchor. ``iterations`` passes are made (the second pass can merge
shortcuts found in the first).

A shortcut is accepted only if
    * its cost (same weights as the planners: length x back_cost when reversing,
      + switch_back_cost per gear change incl. the junctions, + steer_change_cost per
      rad of steering change, steering estimated from the curvature of each step) is
      lower than the part it replaces by more than ``min_gain``,
    * its curvature is at most the path's own maximum curvature (RRT* keeps a 10 %
      reserve for the controller; smoothing must not use it up) -- but at least
      ``curvature_floor`` (0.9) x the vehicle limit, so straight inputs can be shortcut,
    * it is collision free with the inflated footprint, and its minimum real-footprint
      clearance is not lower than min(that of the replaced part, ``keep_clearance``).
The result is used only if the total cost drops by at least ``min_total_gain``
(5 %); otherwise the input is returned. Start and goal poses are unchanged. Gear-change points can move or disappear (that is
one of the gains).

Why not gradient-descent smoothing (Dolgov et al., 2010)? It was implemented first:
the paths of both planners consist of maximum-curvature RS arcs; with fixed ends and
cusps every descent step pulls the arcs towards their chords and pushes the curvature
at the fixed ends above the vehicle limit (0.26 -> 0.46-0.70 1/m after 10-40 steps),
so no step was ever feasible and the paths stayed unchanged. Shortcutting stays on
feasible RS curves by construction.

Written for this project; not adapted from PythonRobotics.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from src.common.types import Path
from src.common.utils import wrap_angle
from src.environment.parking_env import ParkingEnv
from src.planners.reeds_shepp import all_reeds_shepp_paths, sample_rs_path


@dataclass
class SmoothingConfig:
    anchor_spacing: float = 0.5  # [m] distance between candidate shortcut endpoints
    max_candidates: int = 4  # RS candidates tried per anchor pair (cheapest first)
    back_cost: float = 2.0  # same weights as Hybrid A* / RRT*
    switch_back_cost: float = 10.0
    steer_change_cost: float = 2.0  # per rad of steering change (Hybrid A* weight); a
    #   shortcut that adds full-lock L<->R switches must pay for them, otherwise the
    #   paths get shorter but harder to track (2 of 6 Hybrid A* paths failed to park)
    min_gain: float = 0.05  # required cost reduction per shortcut
    # The smoothed path is used only if its TOTAL cost is at least this much lower
    # (relative). Small gains are not worth it: on Hybrid A* paths 1-3 % shorter paths
    # replaced the straight final approach into the stall by a late steering switch,
    # and 2 of 6 no longer parked in closed loop.
    min_total_gain: float = 0.05
    keep_clearance: float = 0.3  # [m] see module docstring
    step_size: float = 0.1  # [m] sampling of the RS curves
    curvature_floor: float = 0.9  # x vehicle max curvature, see smooth_path


def split_by_direction(path: Path) -> list[Path]:
    """Split a path into consecutive segments with constant ``direction``.

    The cusp pose ends one segment and starts the next (with the new direction).
    """
    if not path:
        return []
    segments: list[Path] = []
    cur: Path = [path[0]]
    for prev, pt in zip(path, path[1:]):
        if pt[3] != cur[-1][3]:
            if len(cur) > 1:
                segments.append(cur)
                cur = [(*prev[:3], pt[3])]
            else:
                cur = [(*cur[0][:3], pt[3])]
        cur.append(pt)
    if len(cur) > 1:
        segments.append(cur)
    return segments


def path_cost(path: Path, back_cost: float = 2.0, switch_back_cost: float = 10.0) -> float:
    """Planner cost of a path: length x back_cost when reversing + gear-change penalty."""
    cost = 0.0
    for a, b in zip(path, path[1:]):
        ds = math.hypot(b[0] - a[0], b[1] - a[1])
        cost += ds * (back_cost if b[3] < 0 else 1.0)
        if a[3] != b[3]:
            cost += switch_back_cost
    return cost


def max_path_curvature(path: Path) -> float:
    """Largest |d yaw / ds| over the path's steps (zero-length steps skipped) [1/m]."""
    best = 0.0
    for a, b in zip(path, path[1:]):
        ds = math.hypot(b[0] - a[0], b[1] - a[1])
        if ds > 1e-6:
            best = max(best, abs(wrap_angle(b[2] - a[2])) / ds)
    return best


def smooth_path(path: Path, env: ParkingEnv, iterations: int = 2, config: SmoothingConfig | None = None) -> Path:
    """Return a cheaper (or the same), still feasible path between the same end poses."""
    if path is None or len(path) < 3:
        return path
    cfg = config or SmoothingConfig()
    # shortcut curvature: the input's own peak (sampling noise of ~1e-3 tolerated), at
    # least curvature_floor x the vehicle limit (straight inputs), never above the limit
    k_max = env.params.max_curvature
    kappa = min(max(max_path_curvature(path) * (1.0 + 1e-3), cfg.curvature_floor * k_max), k_max)
    out = path
    for _ in range(max(1, iterations)):
        new = _shortcut_pass(out, env, kappa, cfg)
        if new is out:
            break
        out = new
    if out is path:
        return path
    before, after = full_cost(path, env, cfg), full_cost(out, env, cfg)
    return out if after <= (1.0 - cfg.min_total_gain) * before else path


def full_cost(path: Path, env: ParkingEnv, cfg: SmoothingConfig | None = None) -> float:
    """``path_cost`` + steering-change cost (the quantity shortcutting minimises)."""
    cfg = cfg or SmoothingConfig()
    steer = _step_steering(path, env)
    return path_cost(path, cfg.back_cost, cfg.switch_back_cost) + cfg.steer_change_cost * float(
        np.sum(np.abs(np.diff(steer[1:])))
    )


# --------------------------------------------------------------------- helpers
def _anchors(path: Path, spacing: float) -> list[int]:
    idx = [0]
    travelled = 0.0
    for i in range(1, len(path)):
        a, b = path[i - 1], path[i]
        travelled += math.hypot(b[0] - a[0], b[1] - a[1])
        cusp = i + 1 < len(path) and path[i + 1][3] != b[3]
        if travelled >= spacing or cusp:
            idx.append(i)
            travelled = 0.0
    if idx[-1] != len(path) - 1:
        idx.append(len(path) - 1)
    return idx


def _min_clearance(path: Path, env: ParkingEnv) -> float:
    return min(env.min_clearance((p[0], p[1], p[2])) for p in path) if path else math.inf


def _shortcut_pass(path: Path, env: ParkingEnv, kappa: float, cfg: SmoothingConfig) -> Path:
    anchors = _anchors(path, cfg.anchor_spacing)
    # per-step cost of the original path (motion into point i), for fast part costs
    step_cost = np.zeros(len(path))
    for i in range(1, len(path)):
        a, b = path[i - 1], path[i]
        step_cost[i] = math.hypot(b[0] - a[0], b[1] - a[1]) * (cfg.back_cost if b[3] < 0 else 1.0)
        if a[3] != b[3]:
            step_cost[i] += cfg.switch_back_cost
    steer = _step_steering(path, env)
    for i in range(2, len(path)):
        step_cost[i] += cfg.steer_change_cost * abs(steer[i] - steer[i - 1])
    cum = np.cumsum(step_cost)

    out: Path = [path[0]]
    changed = False
    k = 0
    while k < len(anchors) - 1:
        i = anchors[k]
        done = False
        for m in range(len(anchors) - 1, k + 1, -1):  # farthest first; k+1 = plain step
            j = anchors[m]
            part_cost = cum[j] - cum[i]
            shortcut = _best_rs(path, steer, i, j, part_cost, env, kappa, cfg)
            if shortcut is not None:
                out.extend(shortcut[1:])
                k, changed, done = m, True, True
                break
        if not done:
            out.extend(path[anchors[k] + 1: anchors[k + 1] + 1])
            k += 1
    return out if changed else path


def _step_steering(path: Path, env: ParkingEnv) -> np.ndarray:
    """Steering angle of the motion into each point, from the step curvature [rad]."""
    L = env.params.wheelbase
    out = np.zeros(len(path))
    for i in range(1, len(path)):
        a, b = path[i - 1], path[i]
        ds = math.hypot(b[0] - a[0], b[1] - a[1])
        if ds > 1e-6:
            # travel-frame curvature; steering sign flips when reversing
            out[i] = b[3] * math.atan(L * wrap_angle(b[2] - a[2]) / ds)
        else:
            out[i] = out[i - 1]
    return out


def _best_rs(path: Path, steer: np.ndarray, i: int, j: int, part_cost: float, env: ParkingEnv,
             kappa: float, cfg: SmoothingConfig):
    """Cheapest valid RS replacement of path[i..j] (as a sampled Path) or None."""
    a, b = path[i], path[j]
    prev_dir = path[i][3] if i > 0 else 0  # direction of the motion arriving at i
    next_dir = path[j + 1][3] if j + 1 < len(path) else 0  # motion leaving j
    prev_steer = steer[i] if i > 0 else None
    next_steer = steer[j + 1] if j + 1 < len(path) else None
    radius = 1.0 / kappa
    lock = math.atan(env.params.wheelbase * kappa)
    turn = {"L": 1.0, "S": 0.0, "R": -1.0}
    cands = []
    for rs in all_reeds_shepp_paths(a[:3], b[:3], kappa):
        cost, prev, st_prev = 0.0, prev_dir, prev_steer
        for kind, seg in zip(rs.types, rs.lengths):
            d = 1 if seg > 0 else -1
            st = turn[kind] * lock * d  # L = left turn of the heading -> steer sign by direction
            cost += abs(seg) * radius * (cfg.back_cost if d < 0 else 1.0)
            if prev and d != prev:
                cost += cfg.switch_back_cost
            if st_prev is not None:
                cost += cfg.steer_change_cost * abs(st - st_prev)
            prev, st_prev = d, st
        if next_dir and prev != next_dir:
            cost += cfg.switch_back_cost
        if next_steer is not None:
            cost += cfg.steer_change_cost * abs(next_steer - st_prev)
        # the replaced part's own junction terms, for a fair comparison
        ref = part_cost + (cfg.switch_back_cost if next_dir and path[j][3] != next_dir else 0.0)
        if next_steer is not None:
            ref += cfg.steer_change_cost * abs(next_steer - steer[j])
        if cost < ref - cfg.min_gain:
            cands.append((cost, rs))
    if not cands:
        return None
    cands.sort(key=lambda c: c[0])
    floor = None
    for _, rs in cands[: cfg.max_candidates]:
        samples = sample_rs_path(rs, a[:3], kappa, cfg.step_size)
        if not env.is_path_collision_free(samples):
            continue
        if floor is None:
            floor = min(_min_clearance(path[i:j + 1], env), cfg.keep_clearance)
        if _min_clearance(samples, env) < floor - 1e-3:
            continue
        # the RS sampler labels the first point with the first segment's direction,
        # which is the motion leaving a: consistent with the path convention
        return samples
    return None
