"""Reeds-Shepp curves: shortest paths for a car that can drive forward and backward.

Owner: Person A.

A Reeds-Shepp path is a sequence of at most 5 segments, each either a circular arc of
minimum turning radius (L = left, R = right) or a straight line (S), driven forward or
backward. The shortest path between two poses (ignoring obstacles) is found by
evaluating the 48 path "words" of Reeds & Shepp (1990), obtained from 9 base formulas
combined with the timeflip / reflect / backwards symmetries.

References:
    Reeds, J. A., & Shepp, L. A. (1990). Optimal paths for a car that goes both
    forwards and backwards. Pacific Journal of Mathematics, 145(2), 367-393.
    (Base formulas 8.1-8.11 follow the paper's section 8; the structure of the
    symmetry handling follows the well-known formulation used e.g. in OMPL's
    ReedsSheppStateSpace, https://ompl.kavrakilab.org, BSD-3-Clause.)

Not adapted from PythonRobotics.

Usage:
    * ``reeds_shepp_length(start, goal, max_curvature)``  -> float (fast, no sampling)
    * ``reeds_shepp_path(start, goal, max_curvature, step_size)`` -> Path (shortest, sampled)
    * ``all_reeds_shepp_paths(...)`` -> all feasible candidates sorted by length
      (Hybrid A* analytic expansion can try several of them against obstacles).

Collision checking is NOT done here; that is the caller's responsibility.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING

from src.common.types import Path, PathPoint, State

if TYPE_CHECKING:
    from src.environment.parking_env import ParkingEnv

ZERO = 1e-9
PI = math.pi
HALF_PI = math.pi / 2.0

# --------------------------------------------------------------------------- types


@dataclass(frozen=True)
class RSPath:
    """A Reeds-Shepp path in normalised units (turning radius = 1).

    ``types[i]`` is one of ``"L"``, ``"S"``, ``"R"``; ``lengths[i]`` is the signed
    segment length (arc angle for L/R, distance for S). Negative = reverse driving.
    """

    types: tuple[str, ...]
    lengths: tuple[float, ...]

    @property
    def normalized_length(self) -> float:
        return sum(abs(v) for v in self.lengths)

    def length(self, max_curvature: float) -> float:
        """Path length in metres for the given maximum curvature [1/m]."""
        return self.normalized_length / max_curvature

    @property
    def gear_changes(self) -> int:
        signs = [1 if v > 0 else -1 for v in self.lengths]
        return sum(1 for a, b in zip(signs, signs[1:]) if a != b)


# ------------------------------------------------------------------------- helpers


def _mod2pi(x: float) -> float:
    """Wrap to [-pi, pi]."""
    v = math.fmod(x, 2.0 * PI)
    if v < -PI:
        v += 2.0 * PI
    elif v > PI:
        v -= 2.0 * PI
    return v


def _polar(x: float, y: float) -> tuple[float, float]:
    return math.hypot(x, y), math.atan2(y, x)


def _tau_omega(u: float, v: float, xi: float, eta: float, phi: float) -> tuple[float, float]:
    delta = _mod2pi(u - v)
    a = math.sin(u) - math.sin(delta)
    b = math.cos(u) - math.cos(delta) - 1.0
    t1 = math.atan2(eta * a - xi * b, xi * a + eta * b)
    t2 = 2.0 * (math.cos(delta) - math.cos(v) - math.cos(u)) + 3.0
    tau = _mod2pi(t1 + PI) if t2 < 0 else _mod2pi(t1)
    omega = _mod2pi(tau - u + v - phi)
    return tau, omega


# ------------------------------------------------- base formulas (Reeds & Shepp §8)
# Each returns (t, u, v) or None. Inputs are the goal pose in the start frame,
# normalised by the turning radius.


def _lp_sp_lp(x: float, y: float, phi: float):  # 8.1
    u, t = _polar(x - math.sin(phi), y - 1.0 + math.cos(phi))
    if t >= -ZERO:
        v = _mod2pi(phi - t)
        if v >= -ZERO:
            return t, u, v
    return None


def _lp_sp_rp(x: float, y: float, phi: float):  # 8.2
    u1, t1 = _polar(x + math.sin(phi), y - 1.0 - math.cos(phi))
    u1 = u1 * u1
    if u1 >= 4.0:
        u = math.sqrt(u1 - 4.0)
        theta = math.atan2(2.0, u)
        t = _mod2pi(t1 + theta)
        v = _mod2pi(t - phi)
        if t >= -ZERO and v >= -ZERO:
            return t, u, v
    return None


def _lp_rm_l(x: float, y: float, phi: float):  # 8.3 / 8.4
    xi = x - math.sin(phi)
    eta = y - 1.0 + math.cos(phi)
    u1, theta = _polar(xi, eta)
    if u1 <= 4.0:
        u = -2.0 * math.asin(0.25 * u1)
        t = _mod2pi(theta + 0.5 * u + PI)
        v = _mod2pi(phi - t + u)
        if t >= -ZERO and u <= ZERO:
            return t, u, v
    return None


def _lp_rup_lum_rm(x: float, y: float, phi: float):  # 8.7
    xi = x + math.sin(phi)
    eta = y - 1.0 - math.cos(phi)
    rho = 0.25 * (2.0 + math.hypot(xi, eta))
    if rho <= 1.0:
        u = math.acos(rho)
        t, v = _tau_omega(u, -u, xi, eta, phi)
        if t >= -ZERO and v <= ZERO:
            return t, u, v
    return None


def _lp_rum_lum_rp(x: float, y: float, phi: float):  # 8.8
    xi = x + math.sin(phi)
    eta = y - 1.0 - math.cos(phi)
    rho = (20.0 - xi * xi - eta * eta) / 16.0
    if 0.0 <= rho <= 1.0:
        u = -math.acos(rho)
        if u >= -HALF_PI:
            t, v = _tau_omega(u, u, xi, eta, phi)
            if t >= -ZERO and v >= -ZERO:
                return t, u, v
    return None


def _lp_rm_sm_lm(x: float, y: float, phi: float):  # 8.9
    xi = x - math.sin(phi)
    eta = y - 1.0 + math.cos(phi)
    rho, theta = _polar(xi, eta)
    if rho >= 2.0:
        r = math.sqrt(rho * rho - 4.0)
        u = 2.0 - r
        t = _mod2pi(theta + math.atan2(r, -2.0))
        v = _mod2pi(phi - HALF_PI - t)
        if t >= -ZERO and u <= ZERO and v <= ZERO:
            return t, u, v
    return None


def _lp_rm_sm_rm(x: float, y: float, phi: float):  # 8.10
    xi = x + math.sin(phi)
    eta = y - 1.0 - math.cos(phi)
    rho, theta = _polar(-eta, xi)
    if rho >= 2.0:
        t = theta
        u = 2.0 - rho
        v = _mod2pi(t + HALF_PI - phi)
        if t >= -ZERO and u <= ZERO and v <= ZERO:
            return t, u, v
    return None


def _lp_rm_slm_rp(x: float, y: float, phi: float):  # 8.11
    xi = x + math.sin(phi)
    eta = y - 1.0 - math.cos(phi)
    rho, _ = _polar(xi, eta)
    if rho >= 2.0:
        u = 4.0 - math.sqrt(rho * rho - 4.0)
        if u <= ZERO:
            t = _mod2pi(math.atan2((4.0 - u) * xi - 2.0 * eta, -2.0 * xi + (u - 4.0) * eta))
            v = _mod2pi(t - phi)
            if t >= -ZERO and v >= -ZERO:
                return t, u, v
    return None


# ------------------------------------------------------------- path families


def _add(paths: list[RSPath], types: str, lengths: tuple[float, ...]) -> None:
    paths.append(RSPath(tuple(types), tuple(lengths)))


def _csc(x: float, y: float, phi: float, paths: list[RSPath]) -> None:
    for formula, word, rword in ((_lp_sp_lp, "LSL", "RSR"), (_lp_sp_rp, "LSR", "RSL")):
        if (r := formula(x, y, phi)) is not None:
            t, u, v = r
            _add(paths, word, (t, u, v))
        if (r := formula(-x, y, -phi)) is not None:  # timeflip
            t, u, v = r
            _add(paths, word, (-t, -u, -v))
        if (r := formula(x, -y, -phi)) is not None:  # reflect
            t, u, v = r
            _add(paths, rword, (t, u, v))
        if (r := formula(-x, -y, phi)) is not None:  # timeflip + reflect
            t, u, v = r
            _add(paths, rword, (-t, -u, -v))


def _ccc(x: float, y: float, phi: float, paths: list[RSPath]) -> None:
    if (r := _lp_rm_l(x, y, phi)) is not None:
        t, u, v = r
        _add(paths, "LRL", (t, u, v))
    if (r := _lp_rm_l(-x, y, -phi)) is not None:
        t, u, v = r
        _add(paths, "LRL", (-t, -u, -v))
    if (r := _lp_rm_l(x, -y, -phi)) is not None:
        t, u, v = r
        _add(paths, "RLR", (t, u, v))
    if (r := _lp_rm_l(-x, -y, phi)) is not None:
        t, u, v = r
        _add(paths, "RLR", (-t, -u, -v))

    # backwards
    xb = x * math.cos(phi) + y * math.sin(phi)
    yb = x * math.sin(phi) - y * math.cos(phi)
    if (r := _lp_rm_l(xb, yb, phi)) is not None:
        t, u, v = r
        _add(paths, "LRL", (v, u, t))
    if (r := _lp_rm_l(-xb, yb, -phi)) is not None:
        t, u, v = r
        _add(paths, "LRL", (-v, -u, -t))
    if (r := _lp_rm_l(xb, -yb, -phi)) is not None:
        t, u, v = r
        _add(paths, "RLR", (v, u, t))
    if (r := _lp_rm_l(-xb, -yb, phi)) is not None:
        t, u, v = r
        _add(paths, "RLR", (-v, -u, -t))


def _cccc(x: float, y: float, phi: float, paths: list[RSPath]) -> None:
    if (r := _lp_rup_lum_rm(x, y, phi)) is not None:
        t, u, v = r
        _add(paths, "LRLR", (t, u, -u, v))
    if (r := _lp_rup_lum_rm(-x, y, -phi)) is not None:
        t, u, v = r
        _add(paths, "LRLR", (-t, -u, u, -v))
    if (r := _lp_rup_lum_rm(x, -y, -phi)) is not None:
        t, u, v = r
        _add(paths, "RLRL", (t, u, -u, v))
    if (r := _lp_rup_lum_rm(-x, -y, phi)) is not None:
        t, u, v = r
        _add(paths, "RLRL", (-t, -u, u, -v))

    if (r := _lp_rum_lum_rp(x, y, phi)) is not None:
        t, u, v = r
        _add(paths, "LRLR", (t, u, u, v))
    if (r := _lp_rum_lum_rp(-x, y, -phi)) is not None:
        t, u, v = r
        _add(paths, "LRLR", (-t, -u, -u, -v))
    if (r := _lp_rum_lum_rp(x, -y, -phi)) is not None:
        t, u, v = r
        _add(paths, "RLRL", (t, u, u, v))
    if (r := _lp_rum_lum_rp(-x, -y, phi)) is not None:
        t, u, v = r
        _add(paths, "RLRL", (-t, -u, -u, -v))


def _ccsc(x: float, y: float, phi: float, paths: list[RSPath]) -> None:
    h = HALF_PI
    if (r := _lp_rm_sm_lm(x, y, phi)) is not None:
        t, u, v = r
        _add(paths, "LRSL", (t, -h, u, v))
    if (r := _lp_rm_sm_lm(-x, y, -phi)) is not None:
        t, u, v = r
        _add(paths, "LRSL", (-t, h, -u, -v))
    if (r := _lp_rm_sm_lm(x, -y, -phi)) is not None:
        t, u, v = r
        _add(paths, "RLSR", (t, -h, u, v))
    if (r := _lp_rm_sm_lm(-x, -y, phi)) is not None:
        t, u, v = r
        _add(paths, "RLSR", (-t, h, -u, -v))

    if (r := _lp_rm_sm_rm(x, y, phi)) is not None:
        t, u, v = r
        _add(paths, "LRSR", (t, -h, u, v))
    if (r := _lp_rm_sm_rm(-x, y, -phi)) is not None:
        t, u, v = r
        _add(paths, "LRSR", (-t, h, -u, -v))
    if (r := _lp_rm_sm_rm(x, -y, -phi)) is not None:
        t, u, v = r
        _add(paths, "RLSL", (t, -h, u, v))
    if (r := _lp_rm_sm_rm(-x, -y, phi)) is not None:
        t, u, v = r
        _add(paths, "RLSL", (-t, h, -u, -v))

    # backwards
    xb = x * math.cos(phi) + y * math.sin(phi)
    yb = x * math.sin(phi) - y * math.cos(phi)
    if (r := _lp_rm_sm_lm(xb, yb, phi)) is not None:
        t, u, v = r
        _add(paths, "LSRL", (v, u, -h, t))
    if (r := _lp_rm_sm_lm(-xb, yb, -phi)) is not None:
        t, u, v = r
        _add(paths, "LSRL", (-v, -u, h, -t))
    if (r := _lp_rm_sm_lm(xb, -yb, -phi)) is not None:
        t, u, v = r
        _add(paths, "RSLR", (v, u, -h, t))
    if (r := _lp_rm_sm_lm(-xb, -yb, phi)) is not None:
        t, u, v = r
        _add(paths, "RSLR", (-v, -u, h, -t))

    if (r := _lp_rm_sm_rm(xb, yb, phi)) is not None:
        t, u, v = r
        _add(paths, "RSRL", (v, u, -h, t))
    if (r := _lp_rm_sm_rm(-xb, yb, -phi)) is not None:
        t, u, v = r
        _add(paths, "RSRL", (-v, -u, h, -t))
    if (r := _lp_rm_sm_rm(xb, -yb, -phi)) is not None:
        t, u, v = r
        _add(paths, "LSLR", (v, u, -h, t))
    if (r := _lp_rm_sm_rm(-xb, -yb, phi)) is not None:
        t, u, v = r
        _add(paths, "LSLR", (-v, -u, h, -t))


def _ccscc(x: float, y: float, phi: float, paths: list[RSPath]) -> None:
    h = HALF_PI
    if (r := _lp_rm_slm_rp(x, y, phi)) is not None:
        t, u, v = r
        _add(paths, "LRSLR", (t, -h, u, -h, v))
    if (r := _lp_rm_slm_rp(-x, y, -phi)) is not None:
        t, u, v = r
        _add(paths, "LRSLR", (-t, h, -u, h, -v))
    if (r := _lp_rm_slm_rp(x, -y, -phi)) is not None:
        t, u, v = r
        _add(paths, "RLSRL", (t, -h, u, -h, v))
    if (r := _lp_rm_slm_rp(-x, -y, phi)) is not None:
        t, u, v = r
        _add(paths, "RLSRL", (-t, h, -u, h, -v))


# ------------------------------------------------------------ integration


_TURN = {"L": 1.0, "S": 0.0, "R": -1.0}


def _advance(x: float, y: float, yaw: float, kind: str, ds: float) -> tuple[float, float, float]:
    """Move along one segment type by signed normalised distance ``ds`` (radius = 1)."""
    k = _TURN[kind]
    if k == 0.0:
        return x + ds * math.cos(yaw), y + ds * math.sin(yaw), yaw
    new_yaw = yaw + k * ds
    return (
        x + (math.sin(new_yaw) - math.sin(yaw)) / k,
        y - (math.cos(new_yaw) - math.cos(yaw)) / k,
        new_yaw,
    )


def _endpoint(path: RSPath) -> tuple[float, float, float]:
    """End pose of a normalised path starting at the origin with yaw 0."""
    x = y = yaw = 0.0
    for kind, ds in zip(path.types, path.lengths):
        x, y, yaw = _advance(x, y, yaw, kind, ds)
    return x, y, yaw


def _to_local(start: State, goal: State, max_curvature: float) -> tuple[float, float, float]:
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    x = (c * dx + s * dy) * max_curvature
    y = (-s * dx + c * dy) * max_curvature
    phi = _mod2pi(goal[2] - start[2])
    return x, y, phi


def _clean(path: RSPath) -> RSPath:
    """Drop zero-length segments."""
    keep = [(t, v) for t, v in zip(path.types, path.lengths) if abs(v) > ZERO]
    if not keep:
        return RSPath((), ())
    types, lengths = zip(*keep)
    return RSPath(tuple(types), tuple(lengths))


# ------------------------------------------------------------------ public API


def all_reeds_shepp_paths(
    start: State, goal: State, max_curvature: float, tolerance: float = 1e-6
) -> list[RSPath]:
    """All feasible Reeds-Shepp candidates from ``start`` to ``goal``, shortest first.

    Every candidate is verified by integrating it; candidates whose end pose differs
    from the goal by more than ``tolerance`` (normalised units) are discarded.
    """
    if max_curvature <= 0.0:
        raise ValueError("max_curvature must be positive")
    x, y, phi = _to_local(start, goal, max_curvature)
    raw: list[RSPath] = []
    _csc(x, y, phi, raw)
    _ccc(x, y, phi, raw)
    _cccc(x, y, phi, raw)
    _ccsc(x, y, phi, raw)
    _ccscc(x, y, phi, raw)

    result: list[RSPath] = []
    for p in raw:
        ex, ey, eyaw = _endpoint(p)
        if (
            abs(ex - x) <= tolerance
            and abs(ey - y) <= tolerance
            and abs(_mod2pi(eyaw - phi)) <= tolerance
        ):
            result.append(_clean(p))
    result.sort(key=lambda p: p.normalized_length)
    return result


def shortest_reeds_shepp(start: State, goal: State, max_curvature: float) -> RSPath | None:
    paths = all_reeds_shepp_paths(start, goal, max_curvature)
    return paths[0] if paths else None


def reeds_shepp_length(start: State, goal: State, max_curvature: float) -> float:
    """Length [m] of the shortest Reeds-Shepp path (Hybrid A* heuristic / RRT* cost).

    Returns ``math.inf`` if no path is found (should not happen for valid input).
    """
    best = shortest_reeds_shepp(start, goal, max_curvature)
    return best.length(max_curvature) if best is not None else math.inf


def sample_rs_path(
    rs: RSPath, start: State, max_curvature: float, step_size: float = 0.1
) -> Path:
    """Convert a normalised ``RSPath`` into a world-frame ``Path`` sampled every ``step_size`` m.

    Segment end points are always included, so the last point equals the goal exactly
    (up to floating point error). The first point of each segment carries that segment's
    direction; a gear change is therefore visible as two consecutive points at the same
    position with opposite directions.
    """
    if step_size <= 0.0:
        raise ValueError("step_size must be positive")
    radius = 1.0 / max_curvature
    sx, sy, syaw = start
    c, s = math.cos(syaw), math.sin(syaw)

    def to_world(lx: float, ly: float, lyaw: float) -> tuple[float, float, float]:
        wx = sx + radius * (c * lx - s * ly)
        wy = sy + radius * (s * lx + c * ly)
        return wx, wy, _mod2pi(syaw + lyaw)

    if not rs.types:
        return [(sx, sy, _mod2pi(syaw), 1)]

    path: Path = []
    x = y = yaw = 0.0
    for kind, seg in zip(rs.types, rs.lengths):
        direction = 1 if seg > 0 else -1
        n = max(1, math.ceil(abs(seg) * radius / step_size))
        ds = seg / n
        path.append((*to_world(x, y, yaw), direction))
        for _ in range(n):
            x, y, yaw = _advance(x, y, yaw, kind, ds)
            path.append((*to_world(x, y, yaw), direction))
    # remove exact duplicates that share the same direction (segment joins w/o gear change)
    deduped: Path = [path[0]]
    for p in path[1:]:
        q = deduped[-1]
        if p[3] == q[3] and abs(p[0] - q[0]) < 1e-12 and abs(p[1] - q[1]) < 1e-12:
            continue
        deduped.append(p)
    return deduped


def reeds_shepp_path(
    start: State,
    goal: State,
    max_curvature: float,
    step_size: float = 0.1,
) -> Path | None:
    """Return the shortest Reeds-Shepp path (obstacles ignored), sampled every ``step_size`` m.

    Each returned PathPoint carries ``direction`` (+1 forward / -1 reverse).
    """
    best = shortest_reeds_shepp(start, goal, max_curvature)
    if best is None:
        return None
    return sample_rs_path(best, start, max_curvature, step_size)


def first_collision_free_path(
    start: State,
    goal: State,
    env: "ParkingEnv",
    max_curvature: float,
    step_size: float = 0.1,
    max_candidates: int | None = None,
) -> Path | None:
    """Try RS candidates shortest-first; return the first one that is collision free.

    This is the *analytic expansion* step of Hybrid A* and also a simple baseline planner.
    """
    candidates = all_reeds_shepp_paths(start, goal, max_curvature)
    if max_candidates is not None:
        candidates = candidates[:max_candidates]
    for rs in candidates:
        path = sample_rs_path(rs, start, max_curvature, step_size)
        if env.is_path_collision_free(path):
            return path
    return None


class ReedsSheppPlanner:
    """Baseline planner (implements ``Planner``): a single collision-free RS curve, no search.

    Succeeds only when start and goal can be connected by one RS path; otherwise ``None``.
    """

    def __init__(self, step_size: float = 0.1, seed: int | None = None, params=None) -> None:
        from src.vehicle.params import DEFAULT_PARAMS

        self.params = params or DEFAULT_PARAMS
        self.step_size = step_size
        self.seed = seed  # unused (deterministic); kept for a uniform constructor

    def plan(self, start: State, goal: State, env: "ParkingEnv") -> Path | None:
        return first_collision_free_path(start, goal, env, self.params.max_curvature, self.step_size)


def describe(rs: RSPath, max_curvature: float) -> str:
    """Human-readable form, e.g. ``L+2.31m S-1.20m R+0.85m``."""
    radius = 1.0 / max_curvature
    return " ".join(f"{t}{'+' if v > 0 else '-'}{abs(v) * radius:.2f}m" for t, v in zip(rs.types, rs.lengths))


__all__ = [
    "RSPath",
    "PathPoint",
    "all_reeds_shepp_paths",
    "shortest_reeds_shepp",
    "reeds_shepp_length",
    "reeds_shepp_path",
    "sample_rs_path",
    "first_collision_free_path",
    "ReedsSheppPlanner",
    "describe",
]
