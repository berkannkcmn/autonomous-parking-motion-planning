"""Random parking scenarios in the repo's YAML schema (usable by the 2D simulator too).

Every seed gives a different layout and start pose:

* parallel: road width, slot position and length (gap ratio 1.3-1.8), a curb row of cars
  with random lengths/widths/gaps/curb distance/yaw, occasional missing cars and bollards;
  the car approaches in the driving lane from 12-18 m behind the slot.
* perpendicular: stall width (ratio 1.28-1.6), aisle width, number of stalls, occupancy,
  optionally a second row across the aisle; reverse-in goal; the car enters the aisle at
  the end farther from the target stall.
* angled: one-way aisle (+x), stalls at 45-65 deg to it, entered forward (nose-in); stall
  width ratio 1.3-1.6, aisle 4-5.5 m, optionally a mirrored row across the aisle; the car
  enters at the aisle start, the target stall >= ~10 m ahead.

The car always starts some way off and drives up to the slot (it sees the scene unfold with
the lidar map, and adjusts on the way).

With ``require_feasible`` a layout is only accepted if the planner finds a path in 2D
(seeds ``seed*1000 + k`` are tried), so demos never start with an impossible task.

    ros2 run parking_gz gen_random --kind parallel --seed 7 --out /tmp/r7.yaml
"""

from __future__ import annotations

import argparse
import math
import time
from pathlib import Path

import numpy as np
import yaml

from parking_gz.common import add_repo_to_path

KINDS = ("parallel", "perpendicular", "angled")


def _r(v: float) -> float:
    return round(float(v), 3)


EGO_VARIANT = "prius_red"


def _vehicle_pool(max_len: float, van_prob: float):
    """Returns pick(rng) -> catalog vehicle: mostly cars, sometimes vans; never the ego's look."""
    from parking_gz.vehicle_assets import load_catalog
    cat, _ = load_catalog()
    # red is reserved for the ego car (prius_red), so it stands out among the parked ones
    cars = [v for v in cat if v["category"] == "car" and v["color"] != "red" and "red" not in v["id"]
            and v["length"] <= max_len]
    vans = [v for v in cat if v["category"] == "van" and v["length"] <= max_len]

    def pick(rng: np.random.Generator) -> dict:
        group = vans if vans and rng.random() < van_prob else cars
        return group[int(rng.integers(len(group)))]
    return pick


SLOT_INNER_SLACK = (0.05, 0.25)  # [m] neighbour's near end -> the target slot's line
SLOT_END_SLACK = 0.25  # [m] other cars keep at least this much to both lines of their slot


def _parallel(rng: np.random.Generator, p) -> dict:
    """A street with painted slots of ONE length (``slot_pitch``, like a real street); the target
    is one of them. Parked cars stand inside their slots; the two neighbours of the target close to
    the shared line (SLOT_INNER_SLACK), so the free gap is the slot plus a little. ``gap_ratio`` is
    that free gap / vehicle length (what makes the manoeuvre hard), the painted length is
    ``spot.length``."""
    L, W = p.length, p.width
    pitch = rng.uniform(1.25, 1.7) * L  # painted slot length
    road_w = rng.uniform(7.0, 9.5)
    lane_y = 1.25
    slot_x0 = rng.uniform(20.0, 26.0)  # room for the approach: the car comes from the street start
    slot_x1 = slot_x0 + pitch
    n_after = int(rng.integers(2, 4))
    x_max = slot_x1 + n_after * pitch + rng.uniform(0.5, 2.0)

    pick = _vehicle_pool(max_len=pitch - 2 * SLOT_END_SLACK, van_prob=0.15)

    def car(x_center: float, v: dict) -> dict:
        d = rng.uniform(0.15, 0.4)  # distance to the curb
        return {"type": "car", "model": v["id"],
                "center": [_r(x_center), _r(d + v["width"] / 2), _r(rng.uniform(-2.0, 2.0))],
                "length": v["length"], "width": v["width"]}

    obstacles: list[dict] = []
    free_ends = []  # the neighbours' near ends (the free gap)
    lines = []  # slot lines between two other slots (bollards)
    for direction, line in ((-1, slot_x0), (1, slot_x1)):
        k = 0
        while True:
            a, b = sorted((line + direction * k * pitch, line + direction * (k + 1) * pitch))
            if a < 0.3 or b > x_max - 0.3:
                break
            if k > 0:
                lines.append(line + direction * k * pitch)
            v = pick(rng)
            if k == 0:  # the neighbour: always there, close to the target's line
                near = line + direction * rng.uniform(*SLOT_INNER_SLACK)
                obstacles.append(car(near + direction * v["length"] / 2, v))
                free_ends.append(near)
            elif rng.random() > 0.15:  # the others: sometimes an empty slot
                lo, hi = a + SLOT_END_SLACK + v["length"] / 2, b - SLOT_END_SLACK - v["length"] / 2
                obstacles.append(car(rng.uniform(lo, max(lo, hi)), v))
            k += 1
    for cx in lines:
        if rng.random() < 0.3:  # a bollard on the curb at a slot line
            s = 0.15
            obstacles.append({"type": "polygon", "points": [[_r(cx - s), 0.1], [_r(cx + s), 0.1],
                                                             [_r(cx + s), 0.4], [_r(cx - s), 0.4]]})
    gap_ratio = (free_ends[1] - free_ends[0]) / L
    slot = pitch

    xc = (slot_x0 + slot_x1) / 2
    goal = [_r(xc - p.center_offset), lane_y, 0.0]
    # approach: the car drives down the street towards the slot from 12-18 m behind it (it sees
    # the gap come up, passes it and reverses in), in the driving lane, heading with the traffic
    sx = max(slot_x0 - rng.uniform(12.0, 18.0), 3.0)
    # in the driving lane, >= 0.5 m clear of the parked row (wide vans stick out further)
    edge = max((float(o["center"][1]) + float(o["width"]) / 2 for o in obstacles if "width" in o), default=2.2)
    y_lo = max(3.6, edge + p.width / 2 + 0.5)
    y_hi = max(y_lo, min(4.6, road_w - 1.6))
    start = [_r(sx), _r(rng.uniform(y_lo, y_hi)), _r(rng.uniform(-5.0, 5.0))]
    difficulty = "hard" if gap_ratio < 1.4 else ("medium" if gap_ratio < 1.6 else "easy")
    return {"type": "parallel", "difficulty": difficulty, "gap_ratio": _r(gap_ratio),
            "bounds": [0.0, 0.0, _r(x_max), _r(road_w)],
            "spot": {"center": [_r(xc), 1.25], "yaw": 0.0, "length": _r(slot), "width": 2.5},
            "slot_pitch": _r(pitch), "obstacles": obstacles, "start": start, "goal": goal}


def _perpendicular(rng: np.random.Generator, p) -> dict:
    L = p.length
    stall_w = rng.uniform(1.28, 1.6) * p.width
    depth = 5.0
    aisle = rng.uniform(5.0, 7.0)
    n = int(rng.integers(8, 13))
    x0 = 1.0
    target = int(rng.integers(2, n - 2))
    occupancy = rng.uniform(0.55, 0.9)
    two_rows = rng.random() < 0.5
    y_max = depth + aisle + (depth if two_rows else 0.0)
    x_max = max(x0 + n * stall_w + 1.0, 22.0)

    # vehicles that fit a stall: up to ~0.7 m longer than the stall (sticks into the aisle,
    # as real pickups do) and at least 0.25 m narrower
    base_pick = _vehicle_pool(max_len=depth + 0.7, van_prob=0.05)

    def pick() -> dict:
        for _ in range(50):
            v = base_pick(rng)
            if v["width"] <= stall_w - 0.25:
                return v
        return v

    def car(xc: float, row_y0: float, facing_up: bool) -> dict:
        v = pick()
        length, w = v["length"], v["width"]
        lat = rng.uniform(-1, 1) * 0.6 * max(stall_w - w, 0.0) / 2
        back = rng.uniform(0.0, 0.3)
        cy = row_y0 + 0.25 + back + length / 2 if facing_up else row_y0 - 0.25 - back - length / 2
        nose = 90.0 if rng.random() < 0.5 else -90.0  # nose-in or reversed-in
        return {"type": "car", "model": v["id"], "center": [_r(xc + lat), _r(cy), _r(nose + rng.uniform(-3.0, 3.0))],
                "length": length, "width": w}

    obstacles = []
    for k in range(n):
        xc = x0 + (k + 0.5) * stall_w
        if k != target and (abs(k - target) == 1 or rng.random() < occupancy):
            obstacles.append(car(xc, 0.0, True))  # neighbours of the target are always occupied
        if two_rows and rng.random() < occupancy:
            obstacles.append(car(xc, y_max, False))

    xc = x0 + (target + 0.5) * stall_w
    cy = 0.25 + L / 2
    goal = [_r(xc), _r(cy - p.center_offset), 90.0]
    # approach: the car enters the aisle at the end farther from the target stall and drives
    # along it (heading into the aisle)
    if xc - 3.0 >= (x_max - 3.0) - xc:
        sx, heading = rng.uniform(2.5, 4.0), 0.0
    else:
        sx, heading = x_max - rng.uniform(2.5, 4.0), 180.0
    start = [_r(sx), _r(depth + aisle / 2 + rng.uniform(-0.4, 0.4)), _r(heading + rng.uniform(-5.0, 5.0))]
    ratio = stall_w / p.width
    difficulty = "hard" if ratio < 1.35 else ("medium" if ratio < 1.5 else "easy")
    return {"type": "perpendicular", "difficulty": difficulty, "gap_ratio": _r(ratio),
            "aisle_width": _r(aisle), "bounds": [0.0, 0.0, _r(x_max), _r(y_max)],
            "spot": {"center": [_r(xc), _r(cy)], "yaw": 90.0, "length": depth, "width": _r(stall_w)},
            "goal_mode": "auto", "goal_kind": "tail_in",  # planner may also choose nose-in
            "obstacles": obstacles, "start": start, "goal": goal}


def _angled(rng: np.random.Generator, p) -> dict:
    """Angled (diagonal) stalls along a one-way aisle; nose-in goal.

    South row: stall axis heading psi = -theta (pointing into the row, towards the wall at
    y = 0), entered by turning right while driving +x. Optional north row mirrored
    (psi = +theta, entered by turning left). ``w`` is the stall width perpendicular to its
    axis, so stalls repeat every w / sin(theta) along the aisle.
    """
    theta = math.radians(rng.uniform(45.0, 65.0))
    w = rng.uniform(1.3, 1.6) * p.width
    depth = 5.0  # stall length along its axis
    aisle = rng.uniform(4.0, 5.5)
    pitch = w / math.sin(theta)
    row_h = depth * math.sin(theta) + w * math.cos(theta) + 0.2  # y extent of one row
    n = int(rng.integers(8, 13))
    two_rows = rng.random() < 0.4
    y_max = row_h + aisle + (row_h if two_rows else 0.0)
    x0 = 1.0 + w * math.cos(theta)  # first stall clear of the west end
    x_max = max(x0 + n * pitch + 2.0, 24.0)
    # the car enters at the west end of the one-way aisle: the target stall is >= ~10 m ahead
    k_min = max(3, int(math.ceil((14.0 - x0) / pitch - 0.5)))
    target = int(rng.integers(min(k_min, n - 2), n - 1))
    occupancy = rng.uniform(0.55, 0.9)
    pick = _vehicle_pool(max_len=depth + 0.5, van_prob=0.05)

    def stall_center(k: int, north: bool) -> tuple[float, float, float]:
        psi = theta if north else -theta
        cy = 0.2 + (depth / 2) * math.sin(theta) + (w / 2) * math.cos(theta)
        return x0 + (k + 0.5) * pitch, (y_max - cy if north else cy), psi

    def car(k: int, north: bool) -> dict | None:
        for _ in range(50):
            v = pick(rng)
            if v["width"] <= w - 0.25:
                break
        else:
            return None
        cx, cy, psi = stall_center(k, north)
        lat = rng.uniform(-1, 1) * 0.5 * max(w - v["width"], 0.0) / 2
        back = rng.uniform(0.0, 0.3)  # how far the car stands out of the stall towards the aisle
        # move along the stall axis (out of the row = -u) and sideways (n)
        ux, uy = math.cos(psi), math.sin(psi)
        nx, ny = -uy, ux
        along = (depth - v["length"]) / 2 - back  # nose 0.? m from the stall end
        px, py = cx + ux * along + nx * lat, cy + uy * along + ny * lat
        return {"type": "car", "model": v["id"], "center": [_r(px), _r(py), _r(math.degrees(psi) + rng.uniform(-2, 2))],
                "length": v["length"], "width": v["width"]}

    obstacles = []
    for k in range(n):
        if k != target and (abs(k - target) == 1 or rng.random() < occupancy):
            if (c := car(k, False)) is not None:
                obstacles.append(c)
        if two_rows and rng.random() < occupancy:
            if (c := car(k, True)) is not None:
                obstacles.append(c)

    cx, cy, psi = stall_center(target, False)
    goal = [_r(cx - p.center_offset * math.cos(psi)), _r(cy - p.center_offset * math.sin(psi)), _r(math.degrees(psi))]
    start = [_r(rng.uniform(2.5, 4.0)), _r(row_h + aisle / 2 + rng.uniform(-0.3, 0.3)),
             _r(rng.uniform(-5.0, 5.0))]  # aisle entrance, heading with the traffic
    ratio = w / p.width
    difficulty = "hard" if ratio < 1.38 else ("medium" if ratio < 1.5 else "easy")
    return {"type": "angled", "difficulty": difficulty, "gap_ratio": _r(ratio), "angle_deg": _r(math.degrees(theta)),
            "aisle_width": _r(aisle), "rows": 2 if two_rows else 1, "stall_pitch": _r(pitch), "stall_x0": _r(x0),
            "bounds": [0.0, 0.0, _r(x_max), _r(y_max)],
            "spot": {"center": [_r(cx), _r(cy)], "yaw": _r(math.degrees(psi)), "length": depth, "width": _r(w)},
            "goal_mode": "auto", "goal_kind": "nose_in",  # planner may also choose tail-in
            "obstacles": obstacles, "start": start, "goal": goal}


def with_outlines(obstacles: list[dict]) -> list[dict]:
    """Catalog vehicles -> ``type: polygon`` with their body outline in world coordinates
    (``points``; the model/center/length/width stay for the 3D world). The 2D simulator then
    checks collisions against the same shape the Gazebo physics and the lidar see, instead
    of the bounding box (rounded corners). No-op if the catalog has no outlines."""
    from parking_gz.vehicle_assets import load_catalog
    cat = {v["id"]: v for v in load_catalog()[0]}
    out = []
    for obs in obstacles:
        v = cat.get(obs.get("model"))
        if v is not None and v.get("outline") and obs.get("type", "car") == "car":
            cx, cy, yaw = float(obs["center"][0]), float(obs["center"][1]), math.radians(float(obs["center"][2]))
            c, s = math.cos(yaw), math.sin(yaw)
            obs = {**obs, "type": "polygon",
                   "points": [[_r(cx + x * c - y * s), _r(cy + x * s + y * c)] for x, y in v["outline"]]}
        out.append(obs)
    return out


def generate(kind: str, seed: int, out: Path, require_feasible: bool = True, planner: str = "hybrid_astar_c2f",
             max_tries: int = 15, repo: str | None = None, log=print) -> dict:
    """Write a random scenario YAML to ``out`` and return its dict (plus ``layout_seed``)."""
    add_repo_to_path(repo)
    from src.environment.parking_env import ParkingEnv
    from src.planners import PLANNERS
    from src.vehicle.params import DEFAULT_PARAMS

    if kind == "mixed":
        kind = KINDS[seed % len(KINDS)]
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    for k in range(max_tries):
        sub = seed * 1000 + k
        rng = np.random.default_rng(sub)
        cfg = {"parallel": _parallel, "perpendicular": _perpendicular, "angled": _angled}[kind](rng, DEFAULT_PARAMS)
        cfg["obstacles"] = with_outlines(cfg["obstacles"])
        cfg = {"name": f"random_{kind}_{seed}", **cfg, "safety_margin": 0.1}
        out.write_text("# generated by parking_gz.random_scenario (seed %d, sub-seed %d)\n" % (seed, sub)
                       + yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")
        env = ParkingEnv.from_yaml(out)
        if env.is_collision(env.start) or env.is_collision(env.goal):
            continue
        if env.min_clearance(env.start) < 0.5:  # the car starts in the open, not scraping a parked car
            continue
        if not require_feasible:
            return {**cfg, "layout_seed": sub}
        # feasible within the node's own budget (OPTION_TIME_LIMIT per goal option), so a demo
        # never starts with a task the car would only solve after a planner timeout
        from parking_gz.goal_select import OPTION_TIME_LIMIT, _time_limited
        t0 = time.perf_counter()
        pl = PLANNERS[planner](seed=0)
        with _time_limited(pl, OPTION_TIME_LIMIT):
            path = pl.plan(env.start, env.goal, env)
        ms = (time.perf_counter() - t0) * 1000
        if path is not None:
            log(f"[random] {kind} seed {seed} (sub {sub}): {cfg['difficulty']}, gap ratio {cfg['gap_ratio']}, "
                f"{len(cfg['obstacles'])} obstacles, feasible ({ms:.0f} ms)")
            return {**cfg, "layout_seed": sub}
        log(f"[random] sub-seed {sub}: no path in 2D ({ms:.0f} ms), trying another layout")
    raise RuntimeError(f"no feasible {kind} layout for seed {seed} in {max_tries} tries")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--kind", choices=[*KINDS, "mixed"], default="mixed")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--no-check", action="store_true", help="do not require a 2D-feasible layout")
    ap.add_argument("--repo", default=None)
    args, _ = ap.parse_known_args(argv)
    generate(args.kind, args.seed, args.out, not args.no_check, repo=args.repo)
    print(f"[random] wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
