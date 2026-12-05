"""Hard test cases for planning on what the car senses (level 2).

Finding that shaped them: in the street / parking-lot layouts the three lidars (roof +
bumpers) see every point of the full-knowledge path from the start pose -- even 0.35 m blocks
between the parked cars (3D line of sight against the vehicles' real heights; ``visible``).
So nothing static is "hidden"; what is hard is obstacles the map can hardly represent:

    low     0.6 x 0.6 x 0.35 m block (bumper height; just above the mapper's 0.25 m ground band)
    curb    0.6 x 0.6 x 0.20 m block (below the ground band: a known limit, documented)
    thin    0.1 x 0.1 x 1.2 m pole

The obstacle lies where the full-knowledge path runs into it (body corners / centre along the
path), and the task stays feasible in 2D with it. Each case runs three times: the layout without
the obstacle (baseline, level 1), with obstacles from Gazebo (level 1: knows everything) and
from the lidar map (level 2).

    ros2 run parking_gz hard_cases --n 2
Output: ~/parking_gz_results/hard_cases_<time>/ (scenarios, logs, results.csv, summary.md)
"""

from __future__ import annotations

import argparse
import copy
import csv
import math
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import numpy as np
import yaml
from shapely.affinity import rotate, translate
from shapely.geometry import LineString, Point, Polygon, box

from parking_gz.common import CORNER_LIDARS, LIDAR, add_repo_to_path
from parking_gz.random_scenario import generate

VARIANTS = {  # size [m], height [m]
    "low": (0.6, 0.35),
    "curb": (0.6, 0.20),
    "thin": (0.1, 1.2),
}
EGO_HEIGHT = 1.45  # roof of the ego body the roof lidar looks over [m]
DEFAULT_OBSTACLE_HEIGHT = 1.0  # scenario polygons without a height (bollards)


# ----------------------------------------------------------------------------- visibility
@dataclass(frozen=True)
class Sensor:
    xyz: tuple[float, float, float]
    yaw: float
    h_fov: float  # full horizontal field of view [rad]
    v_min: float
    v_max: float
    r_max: float
    over_ego: bool  # the ego body is an occluder for it (roof lidar)


def sensors_at(state, params) -> list[Sensor]:
    x, y, yaw = state
    c, s = math.cos(yaw), math.sin(yaw)
    out = [Sensor((x + LIDAR.x * c, y + LIDAR.x * s, LIDAR.height), yaw, 2 * math.pi,
                  math.radians(LIDAR.v_min_deg), math.radians(LIDAR.v_max_deg), LIDAR.range_max, True)]
    for b in CORNER_LIDARS:
        bx, by = b.x(params), b.y(params)
        out.append(Sensor((x + bx * c - by * s, y + bx * s + by * c, b.height), yaw + b.yaw, math.radians(b.h_fov_deg),
                          math.radians(b.v_min_deg), math.radians(b.v_max_deg), b.range_max, False))
    return out


def _blocked(p0, p1, occluders: list[tuple[Polygon, float]]) -> bool:
    """Is the 3D segment p0 -> p1 blocked by an extruded polygon (ground .. height)?"""
    seg = LineString([p0[:2], p1[:2]])
    length = seg.length
    if length < 1e-6:
        return False
    for poly, h in occluders:
        inter = seg.intersection(poly)
        if inter.is_empty:
            continue
        for g in getattr(inter, "geoms", [inter]):
            for c in getattr(g, "coords", []):  # z is linear along the segment: extremes at the ends
                t = seg.project(Point(c)) / length
                if p0[2] + t * (p1[2] - p0[2]) < h:
                    return True
    return False


def visible(target: Polygon, height: float, state, params, occluders, ego: Polygon) -> bool:
    """Can any lidar at ``state`` see any part of the target (corners + centre, a few heights)?"""
    pts = list(target.exterior.coords)[:-1] + [target.centroid.coords[0]]
    zs = [z for z in (0.1, height / 2, height - 0.02) if z > 0.0]
    for sen in sensors_at(state, params):
        occ = occluders + ([(ego, EGO_HEIGHT)] if sen.over_ego else [])
        for px, py in pts:
            dx, dy = px - sen.xyz[0], py - sen.xyz[1]
            dist = math.hypot(dx, dy)
            if dist > sen.r_max:
                continue
            rel = (math.atan2(dy, dx) - sen.yaw + math.pi) % (2 * math.pi) - math.pi
            if abs(rel) > sen.h_fov / 2:
                continue
            for z in zs:
                elev = math.atan2(z - sen.xyz[2], dist)
                if sen.v_min <= elev <= sen.v_max and not _blocked(sen.xyz, (px, py, z), occ):
                    return True
    return False


def occluders_of(cfg: dict, cat: dict) -> list[tuple[Polygon, float]]:
    """Scenario obstacles as (polygon, height): catalog vehicles at their real height."""
    add_repo_to_path()
    from src.environment.parking_env import rectangle
    out = []
    for o in cfg["obstacles"]:
        if "points" in o:
            poly = Polygon(o["points"])
        else:
            cx, cy, yaw = o["center"]
            poly = rectangle(float(cx), float(cy), math.radians(float(yaw)), float(o["length"]), float(o["width"]))
        h = cat[o["model"]]["height"] if o.get("model") in cat else float(o.get("height", DEFAULT_OBSTACLE_HEIGHT))
        out.append((poly, h))
    return out


# ----------------------------------------------------------------------------- generation
def _square(x: float, y: float, yaw: float, size: float) -> Polygon:
    return rotate(translate(box(-size / 2, -size / 2, size / 2, size / 2), x, y), yaw, origin=(x, y), use_radians=True)


def candidates(path, p, size: float):
    """Obstacle centres the full-knowledge path runs into: the body corners and centre along
    the path, from 30 % of its length on, late in the manoeuvre first.
    Yields (path fraction, x, y, yaw)."""
    xy = np.array([(q[0], q[1]) for q in path])
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))])
    front, rear, half = p.rear_to_front - size / 2, -p.rear_overhang + size / 2, p.width / 2 - size / 4
    offsets = [(p.center_offset, 0.0), (front, half), (front, -half), (rear, half), (rear, -half)]
    for frac in np.arange(0.85, 0.29, -0.05):
        x, y, yaw = path[min(int(np.searchsorted(s, frac * s[-1])), len(path) - 1)][:3]
        c, sn = math.cos(yaw), math.sin(yaw)
        for u, v in offsets:
            yield float(frac), x + u * c - v * sn, y + u * sn + v * c, yaw


def node_path(env, cfg: dict, planner: str):
    """The path parking_node drives with full knowledge: goal selection (nose-/tail-in) +
    smoothing, as in random_eval.run_2d -- not the raw planner output."""
    from src.metrics import metrics as M
    from src.optimization.smoothing import smooth_path
    from src.planners import PLANNERS
    from parking_gz.goal_select import plan_best
    labels = {"nose_in": ("nose-in", "tail-in"), "tail_in": ("tail-in", "nose-in")}.get(
        cfg.get("goal_kind"), ("scenario goal", "flipped goal"))
    best, _ = plan_best(PLANNERS[planner](seed=0), env.start, env.goal, env, labels,
                        cfg.get("goal_mode") == "auto", smooth_path, M)
    return None if best is None else best.path


def make_case(kind: str, seed: int, variant: str, out: Path, planner: str = "hybrid_astar_c2f",
              log=print) -> dict | None:
    """Write a hard case to ``out``; None if no place on the path keeps the task feasible."""
    add_repo_to_path()
    from src.environment.parking_env import ParkingEnv
    from src.vehicle.footprint import vehicle_polygon

    size, height = VARIANTS[variant]
    base_path = out.with_suffix(".base.yaml")
    base = generate(kind, seed, base_path, log=lambda *_: None)
    env = ParkingEnv.from_yaml(base_path)
    base_path.unlink(missing_ok=True)
    p = env.params
    path = node_path(env, base, planner)
    if path is None:
        return None
    start_keepout = vehicle_polygon(env.start, p, 1.5)
    goal_keepout = vehicle_polygon(env.goal, p, 0.2)
    ws = box(*env.bounds).buffer(-0.2)
    tried = 0
    for frac, cx, cy, yaw in candidates(path, p, size):
        obst = _square(cx, cy, yaw, size)
        if (not ws.contains(obst) or obst.intersects(start_keepout) or obst.intersects(goal_keepout)
                or any(obst.distance(o) < 0.15 for o in env.obstacles)):
            continue
        pts = [[round(a, 3), round(b, 3)] for a, b in list(obst.exterior.coords)[:-1]]
        cfg = {k: v for k, v in copy.deepcopy(base).items() if k != "layout_seed"}
        cfg["name"] = f"hard_{variant}_{kind}_{seed}"
        cfg["hard_case"] = {"variant": variant, "base_seed": seed, "layout_seed": base["layout_seed"],
                            "path_fraction": round(frac, 2), "obstacle_height": height}
        cfg["obstacles"].append({"type": "polygon", "height": height, "points": pts})
        out.write_text(yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")
        env2 = ParkingEnv.from_yaml(out)
        if env2.is_collision(env2.start) or env2.is_collision(env2.goal):
            continue
        tried += 1
        t0 = time.perf_counter()
        ok = node_path(env2, cfg, planner) is not None
        if ok:
            base_path.write_text(yaml.safe_dump({**{k: v for k, v in base.items() if k != "layout_seed"},
                                                 "name": cfg["name"] + "_base"}, sort_keys=False), encoding="utf-8")
            out.write_text(f"# parking_gz.hard_cases: {variant}, {kind} seed {seed}\n"
                           + yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")
            log(f"[hard] {cfg['name']}: obstacle at {frac:.0%} of the path, feasible "
                f"({(time.perf_counter() - t0) * 1000:.0f} ms)")
            return cfg
        if tried >= 5:
            break
    out.unlink(missing_ok=True)
    return None


# ----------------------------------------------------------------------------- running
def run_case(yaml_path: Path, obstacles: str, args, log_dir: Path) -> dict:
    from parking_gz.random_eval import run_gazebo
    row = run_gazebo(yaml_path, args.planner, args.timeout, args.give_up, log_dir,
                     extra=[f"obstacles:={obstacles}"], tag=obstacles)
    text = (log_dir / f"{yaml_path.stem}_{obstacles}.log").read_text(errors="ignore")
    row["estops"] = text.count("EMERGENCY STOP")
    row["blocked_replans"] = text.count("path blocked by a changed obstacle")
    return row


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--n", type=int, default=2, help="cases per kind and variant")
    ap.add_argument("--first-seed", type=int, default=1)
    ap.add_argument("--kinds", nargs="+", default=["parallel", "perpendicular", "angled"])
    ap.add_argument("--variants", nargs="+", default=list(VARIANTS), choices=list(VARIANTS))
    ap.add_argument("--planner", default="hybrid_astar_c2f")
    ap.add_argument("--timeout", type=float, default=200.0, help="wall seconds per Gazebo run")
    ap.add_argument("--give-up", type=float, default=30.0, help="sim seconds without a path -> FAIL")
    ap.add_argument("--generate-only", action="store_true")
    ap.add_argument("--out-dir", type=Path, default=Path.home() / "parking_gz_results")
    args, _ = ap.parse_known_args(argv)

    run_dir = args.out_dir / f"hard_cases_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
    (run_dir / "scenarios").mkdir(parents=True, exist_ok=True)
    (run_dir / "logs").mkdir(parents=True, exist_ok=True)
    cases = []
    for variant in args.variants:
        for kind in args.kinds:
            seed, found = args.first_seed, 0
            while found < args.n and seed < args.first_seed + 6 * args.n:
                yp = run_dir / "scenarios" / f"hard_{variant}_{kind}_{seed}.yaml"
                if make_case(kind, seed, variant, yp) is not None:
                    cases.append((variant, kind, seed, yp))
                    found += 1
                seed += 1
            if found < args.n:
                print(f"[hard] {variant}/{kind}: only {found} cases found")
    print(f"[hard] {len(cases)} cases -> {run_dir / 'scenarios'}", flush=True)
    if args.generate_only:
        return 0

    rows = []
    for k, (variant, kind, seed, yp) in enumerate(cases, 1):
        # baseline: the same layout without the extra obstacle, level 1 -- separates failures
        # the obstacle causes from failures the layout already has
        for obstacles in ("baseline", "gazebo", "lidar"):
            if obstacles == "baseline":
                res = run_case(yp.with_suffix(".base.yaml"), "gazebo", args, run_dir / "logs")
            else:
                res = run_case(yp, obstacles, args, run_dir / "logs")
            r = {"variant": variant, "kind": kind, "seed": seed, "obstacles": obstacles, **res}
            rows.append(r)
            print(f"[{k}/{len(cases)}] {variant:6s} {kind:13s} seed {seed:3d} {obstacles:8s} | "
                  f"{r['gz_status']:7s} {r.get('gz_reason', ''):16s} collision {r.get('gz_collision', '-')!s:5s} "
                  f"clear {r.get('gz_min_clear', math.nan):.2f} m | e-stops {r['estops']} "
                  f"replans {r.get('gz_replans', '-')} ({r['gz_wall_s']} s)", flush=True)

    keys = list(dict.fromkeys(k for r in rows for k in r))
    with (run_dir / "results.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)

    base_ok = {(r["variant"], r["kind"], r["seed"]) for r in rows
               if r["obstacles"] == "baseline" and r["gz_status"] == "SUCCESS"}
    lines = [f"Cases whose baseline (no extra obstacle, level 1) succeeded: {len(base_ok)}/{len(cases)}; "
             "the table counts only those.", "",
             "| variant | obstacles | success | collision | other fail | median clearance | e-stops (mean) |",
             "|---|---|---|---|---|---|---|"]
    for variant in args.variants:
        for obstacles in ("gazebo", "lidar"):
            rs = [r for r in rows if r["variant"] == variant and r["obstacles"] == obstacles
                  and (r["variant"], r["kind"], r["seed"]) in base_ok]
            if not rs:
                continue
            ok = sum(r["gz_status"] == "SUCCESS" for r in rs)
            col = sum(bool(r.get("gz_collision")) for r in rs)
            clr = [r["gz_min_clear"] for r in rs if "gz_min_clear" in r and not math.isnan(r["gz_min_clear"])]
            lines.append(f"| {variant} | {obstacles} | {ok}/{len(rs)} | {col} | {len(rs) - ok - col} | "
                         f"{np.median(clr) if clr else math.nan:.2f} m | {np.mean([r['estops'] for r in rs]):.1f} |")
    summary = "\n".join(lines)
    (run_dir / "summary.md").write_text(summary + "\n")
    print("\n" + summary + f"\n\nCSV: {run_dir / 'results.csv'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
