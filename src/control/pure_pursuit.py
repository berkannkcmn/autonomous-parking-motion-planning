"""Pure Pursuit path tracking controller with forward/reverse segments.

Owner: Person C (implemented by Person A).

How it works:
    * The reference path is split into constant-direction segments (the cusp point
      ends one segment and starts the next). Only the ACTIVE segment is tracked, so
      overlapping forward and reverse parts of a manoeuvre cannot be confused, and the
      closest-point search only moves forward along the segment.
    * Steering: classic Pure Pursuit for a rear-axle reference. With the lookahead
      point at angle ``alpha`` from the TRAVEL heading (yaw, or yaw + pi when
      reversing) and distance ``Ld``, the arc through it has curvature
      ``kappa = 2 sin(alpha) / Ld``. Forward: ``steer = atan(L kappa)``. Reverse: the
      travel heading turns the opposite way for the same steering angle, so
      ``steer = -atan(L kappa)`` (Snider, 2009).
    * Near the segment end the lookahead point is placed on the continuation of the
      segment's final arc (same curvature, from the end pose). A straight extension
      under-steers on short full-lock segments (parallel_hard: 0.2-0.8 m cusps, 3.8 deg
      final heading error); continuing the arc keeps the commanded curvature equal to
      the reference curvature, so the vehicle arrives aligned. Short one-way segments
      (< 1 m) use a longer lookahead; short S-curves keep the base lookahead.
    * Speed: trapezoidal profile limited by ``target_speed`` (<= ``params.max_speed``),
      ``params.max_accel`` and a stopping profile ``sqrt(2 a d)`` towards the segment
      end. A creep speed prevents stalling just before the end. Speed zones: on straight
      stretches (next ``cruise_preview`` m straight) up to ``cruise_speed`` (1.5 m/s), so the
      approach does not crawl; manoeuvres stay at ``target_speed``.
    * Gear change: when the segment end is reached the vehicle has stopped (v = 0);
      the next segment starts only after the wheels are turned to the new steering
      angle at ``params.max_steer_rate`` (steering at standstill).
    * Steering is rate-limited by ``params.max_steer_rate`` and clipped to
      ``params.max_steer``.

Reference: Snider, J. M. (2009). Automatic Steering Methods for Autonomous Automobile
Path Tracking. CMU-RI-TR-09-08.

Written from the reference; not adapted from PythonRobotics.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from src.common.types import Path, State
from src.common.utils import wrap_angle
from src.vehicle.params import DEFAULT_PARAMS, VehicleParams


@dataclass
class PurePursuitConfig:
    # Tuned on the six scenarios (hybrid_astar_c2f paths, dt = 0.1 s, steering-rate
    # limit on): 0.5 m / 0.5 m/s is the only setting of {0.5, 0.7, 1.0} m x {0, 0.3} s x
    # {0.5, 1.0} m/s with no crash and <= 8 cm tracking error everywhere. Longer
    # lookaheads cut the tight reverse arcs of perpendicular_hard (up to 27 cm -> crash);
    # at 1 m/s the steering rate limit cannot follow the RS curvature switches.
    lookahead_base: float = 0.5  # [m]
    lookahead_gain: float = 0.0  # [s] lookahead = base + gain * |v|
    target_speed: float = 0.5  # [m/s] (clipped to params.max_speed)
    creep_speed: float = 0.1  # [m/s] minimum speed while the segment end is ahead
    goal_tolerance: float = 0.1  # [m] is_finished: distance to the final reference pose
    end_tolerance: float = 0.02  # [m] segment end reached when it is this close ahead
    steer_align_tolerance: float = 0.05  # [rad] wheels must be this close before starting
    search_window: int = 60  # closest-point search: points ahead of the last match
    limit_steer_rate: bool = True  # respect params.max_steer_rate
    # Steering-rate-aware speed: within steer_preview metres ahead, the speed is capped
    # so that the wheels can reach the reference steering by the time the vehicle gets
    # there (v <= max_steer_rate * distance / steering change). Hybrid A* paths switch
    # from full right to full left lock instantly; at 0.5 m/s the wheels need ~0.9 m
    # for that, which crashed 2 of 12 random-start parallel runs.
    steer_preview: float = 1.5  # [m]; 0 disables the cap
    # Short segments (the final shuffles of a parallel park): a 0.5 m lookahead corrects
    # a few cm of lateral offset within 0.2-0.6 m by rotating the car, which ends with a
    # 3-8 deg heading error. There, heading matters more than lateral offset (goal
    # tolerance 0.1 m / 3 deg), so the lookahead is raised to short_lookahead.
    short_segment: float = 1.0  # [m] segments shorter than this use short_lookahead
    short_lookahead: float = 1.5  # [m]
    # ...but only when the segment turns one way. A 1.5 m lookahead on a < 1 m segment
    # lies beyond the end, on the continuation of the final arc, so the steering follows
    # that arc and ignores the rest of the segment. Right for a single arc (the final
    # shuffles: constant full lock); wrong for an S-curve (dynamic goal shift, seed 18:
    # 0.99 m, full right then full left lock -> 3.7 deg final heading error). S-curves
    # keep the base lookahead. True restores the old rule (any short segment).
    short_lookahead_on_s_curves: bool = False
    # Speed zones: 0.5 m/s is right for the manoeuvre (tight arcs, cusps), but crawls along the
    # straight approach (25 m = 50 s). Where the next cruise_preview metres of the segment are
    # straight (|reference curvature| <= cruise_max_curvature, radius >= 20 m), the speed may
    # rise to cruise_speed (clipped to params.max_speed); the stopping profile and the
    # steering-rate cap still slow it down for the segment end and coming curves. Above
    # target_speed the lookahead grows by lookahead_speed_gain s per m/s (manoeuvres keep the
    # tuned 0.5 m). cruise_speed = target_speed disables the zones.
    cruise_speed: float = 1.5  # [m/s]
    cruise_max_curvature: float = 0.05  # [1/m]
    cruise_preview: float = 4.0  # [m]
    lookahead_speed_gain: float = 0.5  # [s]


class PurePursuitController:
    """Implements ``src.common.types.Controller``. Call ``reset()`` before a new reference."""

    def __init__(
        self, config: PurePursuitConfig | None = None, params: VehicleParams = DEFAULT_PARAMS
    ) -> None:
        self.config = config or PurePursuitConfig()
        self.params = params
        self.reset()

    # ------------------------------------------------------------------ state
    def reset(self) -> None:
        """Forget the active reference (segment index, progress, speed, steering)."""
        self._ref_key: tuple | None = None
        self._segments: list[np.ndarray] = []  # each (n, 3): x, y, yaw
        self._directions: list[int] = []
        self._cumlen: list[np.ndarray] = []
        self._end_kappa: list[float] = []  # curvature of the final arc, travel frame [1/m]
        self._steer_ref: list[np.ndarray] = []  # reference steering per point [rad]
        self._s_curve: list[bool] = []  # segment steers both left and right
        self._seg = 0
        self._idx = 0
        self._v = 0.0
        self._steer = 0.0
        self._finished = False

    def _load(self, ref: Path) -> None:
        key = (id(ref), len(ref), ref[0], ref[-1])
        if key == self._ref_key:
            return
        steer = self._steer
        self.reset()
        self._steer = steer  # the wheels do not jump when the reference changes
        self._ref_key = key
        for seg in split_segments(ref):
            arr = np.array([p[:3] for p in seg], dtype=float)
            d = np.hypot(np.diff(arr[:, 0]), np.diff(arr[:, 1]))
            self._segments.append(arr)
            self._directions.append(seg[0][3])
            self._cumlen.append(np.concatenate([[0.0], np.cumsum(d)]))
            self._end_kappa.append(_end_curvature(arr, d))
            self._steer_ref.append(_reference_steering(arr, d, seg[0][3], self.params.wheelbase))
            self._s_curve.append(is_s_curve(self._steer_ref[-1], self.config.steer_align_tolerance))

    @property
    def segment_index(self) -> int:
        return self._seg

    @property
    def current_speed(self) -> float:
        return self._v

    # ---------------------------------------------------------------- control
    def step(self, state: State, ref: Path, dt: float) -> tuple[float, float]:
        cfg, p = self.config, self.params
        self._load(ref)
        if self._finished or not self._segments:
            self._v = 0.0
            return 0.0, self._steer

        seg = self._segments[self._seg]
        d = self._directions[self._seg]
        x, y, yaw = state
        end = seg[-1]
        travel_yaw = yaw if d > 0 else yaw + math.pi

        # progress along the active segment (forward-only search)
        hi = min(len(seg), self._idx + cfg.search_window)
        dist = np.hypot(seg[self._idx:hi, 0] - x, seg[self._idx:hi, 1] - y)
        self._idx += int(np.argmin(dist))

        # signed distance to the segment end along the end heading, in travel direction
        end_dir = end[2] if d > 0 else end[2] + math.pi
        to_end = (end[0] - x) * math.cos(end_dir) + (end[1] - y) * math.sin(end_dir)
        arc_left = self._cumlen[self._seg][-1] - self._cumlen[self._seg][self._idx]
        remaining = max(to_end, 0.0) if arc_left < 1.0 else max(arc_left, to_end)

        if remaining <= cfg.end_tolerance and arc_left < 1.0:
            # segment end reached: stop; switch gear on the next call
            self._v = 0.0
            if self._seg + 1 < len(self._segments):
                self._seg += 1
                self._idx = 0
            else:
                self._finished = True
            return 0.0, self._steer

        # steering towards the lookahead point
        ld = (cfg.lookahead_base + cfg.lookahead_gain * abs(self._v)
              + cfg.lookahead_speed_gain * max(abs(self._v) - cfg.target_speed, 0.0))
        if self._cumlen[self._seg][-1] < cfg.short_segment and (
                cfg.short_lookahead_on_s_curves or not self._s_curve[self._seg]):
            ld = max(ld, cfg.short_lookahead)
        tx, ty = self._lookahead_point(seg, end_dir, self._end_kappa[self._seg], x, y, ld)
        alpha = wrap_angle(math.atan2(ty - y, tx - x) - travel_yaw)
        ld_eff = max(math.hypot(tx - x, ty - y), 1e-6)
        kappa = 2.0 * math.sin(alpha) / ld_eff
        steer_des = d * math.atan(p.wheelbase * kappa)
        steer_des = max(-p.max_steer, min(p.max_steer, steer_des))

        if cfg.limit_steer_rate:
            max_ds = p.max_steer_rate * dt
            steer = self._steer + max(-max_ds, min(max_ds, steer_des - self._steer))
        else:
            steer = steer_des
        self._steer = steer

        # standing still at a segment start: turn the wheels first
        if abs(self._v) < 1e-9 and abs(steer_des - steer) > cfg.steer_align_tolerance:
            return 0.0, steer

        # speed profile
        v_max = min(cfg.cruise_speed if self._straight_ahead() else cfg.target_speed, p.max_speed)
        v_stop = math.sqrt(2.0 * p.max_accel * max(remaining - cfg.end_tolerance, 0.0))
        v_des = max(min(v_max, v_stop, self._steer_rate_speed(steer)), cfg.creep_speed)
        speed = abs(self._v)
        speed = min(v_des, speed + p.max_accel * dt) if v_des > speed else max(v_des, speed - p.max_accel * dt)
        # do not overshoot the segment end within this step
        speed = min(speed, max(remaining, 0.0) / dt) if arc_left < 1.0 else speed
        self._v = d * speed
        return self._v, steer

    def _straight_ahead(self) -> bool:
        """Is the next ``cruise_preview`` m of the active segment straight (speed zones)?"""
        cfg = self.config
        if cfg.cruise_speed <= cfg.target_speed:
            return False
        cum = self._cumlen[self._seg]
        ahead = cum[self._idx:] - cum[self._idx]
        n = max(int(np.searchsorted(ahead, cfg.cruise_preview, side="right")), 1)
        thr = math.atan(self.params.wheelbase * cfg.cruise_max_curvature)
        return bool(np.all(np.abs(self._steer_ref[self._seg][self._idx:self._idx + n]) <= thr))

    def _steer_rate_speed(self, steer: float) -> float:
        """Speed cap from the steering changes required within ``steer_preview`` m."""
        cfg, p = self.config, self.params
        if cfg.steer_preview <= 0.0 or not cfg.limit_steer_rate:
            return math.inf
        cum = self._cumlen[self._seg]
        ahead = cum[self._idx:] - cum[self._idx]
        n = int(np.searchsorted(ahead, cfg.steer_preview, side="right"))
        need = np.abs(self._steer_ref[self._seg][self._idx:self._idx + n] - steer) - cfg.steer_align_tolerance
        mask = (need > 0.0) & (ahead[:n] > 1e-6)  # the point under the car gives no time budget
        if not np.any(mask):
            return math.inf
        return float(np.min(p.max_steer_rate * ahead[:n][mask] / need[mask]))

    def _lookahead_point(
        self, seg: np.ndarray, end_dir: float, kappa: float, x: float, y: float, ld: float
    ) -> tuple[float, float]:
        """First point of the segment (from the current index) at least ``ld`` away;
        beyond the segment end, a point on the continuation of the final arc."""
        tail = seg[self._idx:]
        dist = np.hypot(tail[:, 0] - x, tail[:, 1] - y)
        far = np.nonzero(dist >= ld)[0]
        if far.size:
            j = int(far[0])
            return float(tail[j, 0]), float(tail[j, 1])
        ex, ey = float(seg[-1, 0]), float(seg[-1, 1])
        de = math.hypot(ex - x, ey - y)
        ext = max(ld - de, 0.0)
        if abs(kappa) < 1e-6:
            return ex + ext * math.cos(end_dir), ey + ext * math.sin(end_dir)
        h2 = end_dir + kappa * ext
        return (ex + (math.sin(h2) - math.sin(end_dir)) / kappa,
                ey - (math.cos(h2) - math.cos(end_dir)) / kappa)

    def is_finished(self, state: State, ref: Path) -> bool:
        """True when the last segment end has been reached.

        Also true (fallback) when the vehicle stands within ``goal_tolerance`` of the
        final reference pose while on the last segment.
        """
        self._load(ref)
        if self._finished:
            return True
        if self._seg != len(self._segments) - 1 or abs(self._v) > 1e-9:
            return False
        gx, gy = ref[-1][0], ref[-1][1]
        return math.hypot(state[0] - gx, state[1] - gy) <= self.config.goal_tolerance


def _end_curvature(seg: np.ndarray, step_lengths: np.ndarray, span: float = 0.3) -> float:
    """Curvature of the last ``span`` metres of a segment in the travel frame [1/m].

    The travel heading (yaw, or yaw + pi in reverse) turns exactly like the yaw, so the
    yaw change per metre travelled is the travel-frame curvature in both directions.
    """
    total, dyaw, k = 0.0, 0.0, len(step_lengths) - 1
    while k >= 0 and total < span:
        total += step_lengths[k]
        dyaw += wrap_angle(seg[k + 1, 2] - seg[k, 2])
        k -= 1
    return dyaw / total if total > 1e-9 else 0.0


def _reference_steering(seg: np.ndarray, step_lengths: np.ndarray, direction: int, wheelbase: float) -> np.ndarray:
    """Steering angle that drives each point's incoming step of the segment [rad].

    Travel-frame curvature k = d(yaw)/ds; forward steer = atan(L k), reverse = -atan(L k).
    Zero-length steps inherit the previous value.
    """
    out = np.zeros(len(seg))
    for i in range(1, len(seg)):
        ds = step_lengths[i - 1]
        if ds > 1e-6:
            out[i] = direction * math.atan(wheelbase * wrap_angle(seg[i, 2] - seg[i - 1, 2]) / ds)
        else:
            out[i] = out[i - 1]
    out[0] = out[1] if len(seg) > 1 else 0.0
    return out


def is_s_curve(steer_ref: np.ndarray, tolerance: float) -> bool:
    """True when the reference steering goes beyond ``tolerance`` [rad] on BOTH sides."""
    return bool(steer_ref.size) and steer_ref.max() > tolerance and steer_ref.min() < -tolerance


def split_segments(path: Path) -> list[Path]:
    """Split ``path`` into constant-direction segments.

    The pose where the direction changes (cusp) is the last point of one segment and
    the first point of the next. Zero-length segments are dropped.
    """
    if not path:
        return []
    segments: list[Path] = []
    cur: Path = [path[0]]
    for prev, pt in zip(path, path[1:]):
        if pt[3] != cur[-1][3] and len(cur) > 1:
            segments.append(cur)
            cur = [(*prev[:3], pt[3])]
        elif pt[3] != cur[-1][3]:
            cur = [(*cur[0][:3], pt[3])]
        cur.append(pt)
    if len(cur) > 1:
        segments.append(cur)
    return segments
