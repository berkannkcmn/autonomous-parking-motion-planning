"""The team's experiment matrix (simulation/run_experiments.py) in Gazebo as well.

For every scenario x planner x seed the SAME random start (``random_start(env, rng(seed))``,
as in run_experiments) is run in three worlds:

    2d     the repo's 2D pipeline: run_experiments.run_one (kinematic bicycle model)
    gz1    Gazebo, obstacles read from the simulation (level 1: knows everything), physics
    gz2    Gazebo, obstacles only from the lidar map (level 2: realistic lidar), physics

Success is the repo's: a path was found, no real-footprint collision, final pose within
0.1 m / 3 deg of the goal. Rows are appended to runs.csv as they finish (an interrupted
batch resumes where it stopped).

    ros2 run parking_gz gz_experiments --seeds 10
    ros2 run parking_gz gz_experiments --summarize-only --out <dir>
Output: ~/parking_gz_results/gz_experiments/ (scenarios/, logs/, runs.csv, summary.csv, summary.md)
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import platform
import sys
import time
from pathlib import Path

import numpy as np
import yaml

from parking_gz.common import add_repo_to_path

SCENARIOS = [f"{t}_{d}" for t in ("parallel", "perpendicular") for d in ("easy", "medium", "hard")]
PLANNERS = ["hybrid_astar_c2f", "rrt_star"]
WORLDS = ("2d", "gz1", "gz2")
FIELDS = ["scenario", "planner", "seed", "world", "success", "failure_reason", "final_position_error_m",
          "final_heading_error_deg", "gear_changes", "path_length_m", "min_clearance_m", "planning_time_ms",
          "drive_time_s", "replans", "estops", "start_x", "start_y", "start_yaw_deg", "wall_s"]


def start_yaml(scenario: str, seed: int, out_dir: Path) -> tuple[Path, tuple[float, float, float]]:
    """A copy of the team scenario whose start is run_experiments' random start for ``seed``."""
    repo = add_repo_to_path()
    from src.common.utils import SCENARIO_DIR
    from src.environment.parking_env import ParkingEnv
    from src.environment.scenario_builder import random_start
    env = ParkingEnv.from_scenario(scenario)
    start = random_start(env, np.random.default_rng(seed))
    cfg = yaml.safe_load((Path(SCENARIO_DIR) / f"{scenario}.yaml").read_text(encoding="utf-8"))
    cfg["start"] = [round(start[0], 4), round(start[1], 4), round(math.degrees(start[2]), 3)]  # YAML yaw: deg
    cfg["name"] = f"{scenario}_s{seed}"
    out = out_dir / f"{scenario}_s{seed}.yaml"
    out.write_text(yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")
    del repo
    return out, start


def run_2d(scenario: str, planner: str, seed: int) -> dict:
    repo = add_repo_to_path()
    sys.path.insert(0, str(Path(repo) / "simulation"))
    from run_experiments import run_one
    t0 = time.time()
    r = run_one(scenario, planner, seed)
    return {"success": bool(r["success"]), "failure_reason": r.get("failure_reason") or "",
            "final_position_error_m": r.get("final_position_error_m"),
            "final_heading_error_deg": r.get("final_heading_error_deg"),
            "gear_changes": r.get("gear_changes"), "path_length_m": r.get("path_length_m"),
            "min_clearance_m": r.get("min_clearance_m"), "planning_time_ms": r.get("planning_time_ms"),
            "drive_time_s": r.get("drive_time_s"), "replans": 0, "estops": 0, "wall_s": round(time.time() - t0, 1)}


def run_gz(yaml_path: Path, planner: str, seed: int, world: str, log_dir: Path, timeout: float) -> dict:
    from parking_gz.random_eval import run_gazebo
    extra = [f"seed:={seed}"]
    extra += ["obstacles:=gazebo", "lidar:=false"] if world == "gz1" else ["obstacles:=lidar"]
    r = run_gazebo(yaml_path, planner, timeout, 30.0, log_dir, extra=extra, tag=f"{planner}_{world}")
    text = (log_dir / f"{yaml_path.stem}_{planner}_{world}.log").read_text(errors="ignore")
    ok = r.get("gz_status") == "SUCCESS"
    reason = "" if ok else (r.get("gz_reason") or r.get("gz_status", "")).replace(" ", "_")
    plan_ms = None
    for line in text.splitlines():
        if "RESULT" in line and "planning" in line:
            try:
                plan_ms = float(line.split("planning ")[1].split(" ms")[0])
            except (IndexError, ValueError):
                pass
    return {"success": ok, "failure_reason": reason,
            "final_position_error_m": r.get("gz_pos_err"), "final_heading_error_deg": r.get("gz_yaw_err"),
            "gear_changes": r.get("gz_gears"), "path_length_m": r.get("gz_plan_len"),
            "min_clearance_m": r.get("gz_min_clear"), "planning_time_ms": plan_ms,
            "drive_time_s": r.get("gz_time"), "replans": r.get("gz_replans"),
            "estops": text.count("EMERGENCY STOP"), "wall_s": r.get("gz_wall_s")}


# ------------------------------------------------------------------ summary
def summarize(rows: list[dict]) -> list[dict]:
    out = []
    keys = sorted({(r["scenario"], r["planner"], r["world"]) for r in rows},
                  key=lambda k: (SCENARIOS.index(k[0]) if k[0] in SCENARIOS else 99, k[1], WORLDS.index(k[2])))
    for s, p, w in keys:
        g = [r for r in rows if (r["scenario"], r["planner"], r["world"]) == (s, p, w)]
        ok = [r for r in g if str(r["success"]) in ("True", "true", "1")]

        def mean(col, rs=ok):
            v = [float(r[col]) for r in rs if r.get(col) not in (None, "", "nan")]
            return float(np.mean(v)) if v else math.nan

        def median(col):
            v = [float(r[col]) for r in g if r.get(col) not in (None, "", "nan")]
            return float(np.median(v)) if v else math.nan
        fails = {}
        for r in g:
            if r not in ok:
                fails[r["failure_reason"] or "?"] = fails.get(r["failure_reason"] or "?", 0) + 1
        out.append({"scenario": s, "planner": p, "world": w, "runs": len(g),
                    "success_rate": 100.0 * len(ok) / len(g), "final_position_error_m": mean("final_position_error_m"),
                    "final_heading_error_deg": mean("final_heading_error_deg"), "gear_changes": mean("gear_changes"),
                    "path_length_m": mean("path_length_m"), "min_clearance_m": mean("min_clearance_m"),
                    "planning_time_ms": median("planning_time_ms"), "drive_time_s": mean("drive_time_s"),
                    "replans": mean("replans", g), "estops": mean("estops", g),
                    "failures": "; ".join(f"{k} x{v}" for k, v in fails.items())})
    return out


WORLD_TR = {"2d": "2D (kinematik)", "gz1": "Gazebo, Seviye 1", "gz2": "Gazebo, LiDAR"}
PLANNER_TR = {"hybrid_astar_c2f": "Hybrid A\\* (kaba→ince)", "rrt_star": "RRT\\*", "hybrid_astar": "Hybrid A\\*"}


def markdown(summary: list[dict]) -> str:
    head = ["Senaryo", "Planlayıcı", "Ortam", "Başarı (%)", "Konum hatası (m)", "Yönelim hatası (°)",
            "Vites değişimi", "Min. mesafe (m)", "Planlama (ms)", "Sürüş (s)", "Başarısızlıklar"]
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    for r in summary:
        f = lambda v, fmt: "–" if v is None or (isinstance(v, float) and math.isnan(v)) else fmt.format(v)  # noqa: E731
        lines.append("| " + " | ".join([
            r["scenario"], PLANNER_TR.get(r["planner"], r["planner"]), WORLD_TR.get(r["world"], r["world"]),
            f(r["success_rate"], "{:.0f}"), f(r["final_position_error_m"], "{:.3f}"),
            f(r["final_heading_error_deg"], "{:.2f}"), f(r["gear_changes"], "{:.1f}"),
            f(r["min_clearance_m"], "{:.2f}"), f(r["planning_time_ms"], "{:.0f}"), f(r["drive_time_s"], "{:.1f}"),
            r["failures"] or ""]) + " |")
    return "\n".join(lines) + "\n"


def write_summary(out: Path, rows: list[dict]) -> str:
    summary = summarize(rows)
    with (out / "summary.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0]))
        w.writeheader()
        w.writerows(summary)
    md = markdown(summary)
    (out / "summary.md").write_text(md, encoding="utf-8")
    return md


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenarios", nargs="+", default=SCENARIOS)
    ap.add_argument("--planners", nargs="+", default=PLANNERS)
    ap.add_argument("--worlds", nargs="+", default=list(WORLDS), choices=WORLDS)
    ap.add_argument("--seeds", type=int, default=10, help="random starts per cell (seed = 0..N-1)")
    ap.add_argument("--timeout", type=float, default=240.0, help="wall seconds per Gazebo run")
    ap.add_argument("--out", type=Path, default=Path.home() / "parking_gz_results" / "gz_experiments")
    ap.add_argument("--summarize-only", action="store_true")
    args, _ = ap.parse_known_args(argv)
    out = args.out
    (out / "scenarios").mkdir(parents=True, exist_ok=True)
    (out / "logs").mkdir(parents=True, exist_ok=True)
    runs_csv = out / "runs.csv"
    rows = list(csv.DictReader(runs_csv.open())) if runs_csv.exists() else []
    if not args.summarize_only:
        if not (out / "meta.json").exists():
            (out / "meta.json").write_text(json.dumps({
                "date": time.strftime("%Y-%m-%d %H:%M"), "machine": platform.machine(),
                "system": f"{platform.system()} {platform.release()}", "python": platform.python_version(),
                "scenarios": args.scenarios, "planners": args.planners, "seeds": args.seeds, "worlds": args.worlds,
                "lidar_model": "realistic", "gpu": os.environ.get("GALLIUM_DRIVER", "")}, indent=2))
        done = {(r["scenario"], r["planner"], r["seed"], r["world"]) for r in rows}
        jobs = [(s, p, seed, w) for seed in range(args.seeds) for s in args.scenarios for p in args.planners
                for w in args.worlds]
        new = not runs_csv.exists()
        with runs_csv.open("a", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=FIELDS)
            if new:
                writer.writeheader()
            for k, (s, p, seed, w) in enumerate(jobs, 1):
                if (s, p, str(seed), w) in done:
                    continue
                y, start = start_yaml(s, seed, out / "scenarios")
                res = run_2d(s, p, seed) if w == "2d" else run_gz(y, p, seed, w, out / "logs", args.timeout)
                row = {"scenario": s, "planner": p, "seed": seed, "world": w, "start_x": round(start[0], 3),
                       "start_y": round(start[1], 3), "start_yaw_deg": round(math.degrees(start[2]), 2), **res}
                writer.writerow({k_: row.get(k_) for k_ in FIELDS})
                f.flush()
                rows.append({k_: str(row.get(k_)) for k_ in FIELDS})
                fmt = lambda v, n: "-" if v is None else f"{float(v):.{n}f}"  # noqa: E731
                print(f"[{k}/{len(jobs)}] {s:20s} {p:16s} seed {seed:2d} {w:3s} | "
                      f"{'SUCCESS' if res['success'] else 'FAIL ' + str(res['failure_reason']):28s} "
                      f"pos {fmt(res.get('final_position_error_m'), 3)} m, yaw "
                      f"{fmt(res.get('final_heading_error_deg'), 2)} deg ({res.get('wall_s')} s)", flush=True)
    if rows:
        print(write_summary(out, rows))
    print(f"-> {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
