"""Experiment matrix: scenarios x planners x random starts (README section 8.2).

Every run: random start (seeded) -> plan -> smoothing -> Pure Pursuit on the kinematic
bicycle model -> metrics (``src.metrics.metrics.RunMetrics``). A run is successful if a
path was found, the vehicle never touched an obstacle with its REAL footprint, and it
stopped within 0.1 m / 3 deg of the goal.

Outputs (``results/experiments/``):
    runs.csv      one row per run (all metrics + planner statistics)
    summary.csv   aggregated per scenario x planner
    summary.md    the README 8.4 table (Turkish headers)
    meta.json     machine, Python version, settings (timing is machine dependent)

Runs are executed SERIALLY so planning times are comparable (project rule: one
computer, no parallel load from this script).

Examples (from the repo root):
    python simulation/run_experiments.py                       # full matrix, 20 seeds
    python simulation/run_experiments.py --seeds 3 --planners hybrid_astar_c2f
    python simulation/run_experiments.py --scenarios parallel_hard --seeds 5 --no-smooth
    python simulation/run_experiments.py --summarize-only      # re-aggregate runs.csv
"""

from __future__ import annotations

import argparse
import json
import math
import platform
import sys
import time
from dataclasses import asdict
from pathlib import Path as FsPath

REPO_ROOT = FsPath(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
from tqdm import tqdm  # noqa: E402

from src.common.types import Path, State  # noqa: E402
from src.common.utils import RESULTS_DIR  # noqa: E402
from src.control.pure_pursuit import PurePursuitController  # noqa: E402
from src.environment.parking_env import ParkingEnv  # noqa: E402
from src.environment.scenario_builder import random_start  # noqa: E402
from src.metrics.metrics import (  # noqa: E402
    RunMetrics,
    final_errors,
    gear_changes,
    min_clearance_along,
    path_length,
    rms_tracking_error,
)
from src.optimization.smoothing import smooth_path  # noqa: E402
from src.planners import PLANNERS  # noqa: E402
from src.vehicle.bicycle_model import step  # noqa: E402

OUT_DIR = RESULTS_DIR / "experiments"
SCENARIOS = [f"{t}_{d}" for t in ("parallel", "perpendicular") for d in ("easy", "medium", "hard")]
DEFAULT_PLANNERS = ["hybrid_astar_c2f", "rrt_star", "hybrid_astar"]
GOAL_TOL_XY = 0.1  # [m]
GOAL_TOL_YAW_DEG = 3.0  # [deg]
DT = 0.1  # [s]
MAX_DRIVE_TIME = 120.0  # [s]
CLEARANCE_STRIDE = 2  # evaluate min clearance on every 2nd pose (0.1 m path -> 0.2 m)


def track(env: ParkingEnv, ref: Path, start: State) -> tuple[list[State], str]:
    """Drive ``ref`` with Pure Pursuit. Returns (driven poses, failure reason or "")."""
    ctrl = PurePursuitController(params=env.params)
    state = start
    driven = [state]
    for _ in range(int(MAX_DRIVE_TIME / DT)):
        v, steer = ctrl.step(state, ref, DT)
        state = step(state, v, steer, DT, env.params)
        driven.append(state)
        if env.is_collision(state, margin=0.0):  # real crash; the margin is for planning
            return driven, "collision"
        if ctrl.is_finished(state, ref):
            return driven, ""
    return driven, "timeout"


def run_one(scenario: str, planner_name: str, seed: int, smooth: bool = True) -> dict:
    """One episode; returns RunMetrics fields plus extra columns."""
    env = ParkingEnv.from_scenario(scenario)
    start = random_start(env, np.random.default_rng(seed))
    planner = PLANNERS[planner_name](seed=seed)
    t0 = time.perf_counter()
    path = planner.plan(start, env.goal, env)
    planning_ms = (time.perf_counter() - t0) * 1000.0
    stats = getattr(planner, "last_stats", None)
    m = RunMetrics(scenario, planner_name, seed, False, planning_time_ms=planning_ms)
    extra = {
        "start_x": start[0], "start_y": start[1], "start_yaw_deg": math.degrees(start[2]),
        "expansions": getattr(stats, "expansions", None), "smoothing_time_ms": 0.0,
        "smoothed": False, "gear_changes_raw": None, "drive_time_s": None,
    }
    if path is None:
        m.failure_reason = "no_path:" + (getattr(stats, "failure_reason", "") or "unknown")
        return {**m.to_dict(), **extra}

    extra["gear_changes_raw"] = gear_changes(path)
    if smooth:
        t1 = time.perf_counter()
        smoothed = smooth_path(path, env)
        extra["smoothing_time_ms"] = (time.perf_counter() - t1) * 1000.0
        extra["smoothed"] = smoothed is not path
        path = smoothed

    m.gear_changes = gear_changes(path)
    m.path_length_m = path_length(path)
    m.min_clearance_m = min_clearance_along(path[::CLEARANCE_STRIDE] + [path[-1]], env)

    driven, reason = track(env, path, start)
    extra["drive_time_s"] = (len(driven) - 1) * DT
    final = driven[-1]
    m.final_position_error_m, m.final_heading_error_deg = final_errors(final, env.goal)
    m.rms_tracking_error_m = rms_tracking_error(driven, path)
    if not reason and (m.final_position_error_m > GOAL_TOL_XY or m.final_heading_error_deg > GOAL_TOL_YAW_DEG):
        reason = "goal_not_reached"
    m.failure_reason = reason
    m.success = reason == ""
    return {**m.to_dict(), **extra}


# ------------------------------------------------------------------ aggregation
COLUMNS_TR = {
    "success_rate": "Başarı (%)",
    "final_position_error_m": "Konum hatası (m)",
    "final_heading_error_deg": "Yönelim hatası (°)",
    "gear_changes": "Vites değişimi",
    "path_length_m": "Yol uzunluğu (m)",
    "min_clearance_m": "Min. mesafe (m)",
    "planning_time_ms": "Planlama (ms)",
    "rms_tracking_error_m": "RMS takip (m)",
}
PLANNER_TR = {"hybrid_astar_c2f": "Hybrid A\\* (kaba→ince)", "hybrid_astar": "Hybrid A\\*", "rrt_star": "RRT\\*"}
TYPE_TR = {"parallel": "Paralel", "perpendicular": "Dik"}


def summarize(runs: pd.DataFrame) -> pd.DataFrame:
    """Per scenario x planner: success rate, means over successful runs, median planning time."""
    rows = []
    for (scenario, planner), g in runs.groupby(["scenario", "planner"], sort=False):
        ok = g[g.success]
        reasons = g.failure_reason.astype("string").fillna("")
        planned = g[~reasons.str.startswith("no_path")]
        row = {
            "scenario": scenario, "planner": planner, "runs": len(g),
            "success_rate": 100.0 * len(ok) / len(g),
            "plan_rate": 100.0 * len(planned) / len(g),
            "planning_time_ms": g.planning_time_ms.median(),
            "planning_time_ms_p90": g.planning_time_ms.quantile(0.9),
            "failures": "; ".join(f"{k} x{v}" for k, v in reasons[~g.success].value_counts().items()),
        }
        for col in ("final_position_error_m", "final_heading_error_deg", "gear_changes", "path_length_m",
                    "min_clearance_m", "rms_tracking_error_m"):
            row[col] = ok[col].mean() if len(ok) else math.nan
        rows.append(row)
    return pd.DataFrame(rows)


def markdown_table(summary: pd.DataFrame) -> str:
    head = ["Park tipi", "Zorluk", "Planlayıcı"] + list(COLUMNS_TR.values())
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    fmt = {"success_rate": "{:.0f}", "final_position_error_m": "{:.3f}", "final_heading_error_deg": "{:.2f}",
           "gear_changes": "{:.1f}", "path_length_m": "{:.1f}", "min_clearance_m": "{:.2f}",
           "planning_time_ms": "{:.0f}", "rms_tracking_error_m": "{:.3f}"}
    for _, r in summary.iterrows():
        kind, diff = r.scenario.split("_", 1)
        cells = [TYPE_TR.get(kind, kind), diff, PLANNER_TR.get(r.planner, r.planner)]
        cells += ["–" if pd.isna(r[c]) else fmt[c].format(r[c]) for c in COLUMNS_TR]
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines) + "\n"


def write_outputs(runs: pd.DataFrame, out_dir: FsPath) -> pd.DataFrame:
    out_dir.mkdir(parents=True, exist_ok=True)
    summary = summarize(runs)
    summary.to_csv(out_dir / "summary.csv", index=False)
    (out_dir / "summary.md").write_text(markdown_table(summary), encoding="utf-8")
    return summary


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scenarios", nargs="+", default=SCENARIOS)
    parser.add_argument("--planners", nargs="+", default=DEFAULT_PLANNERS, choices=list(PLANNERS))
    parser.add_argument("--seeds", type=int, default=20, help="random starts per cell (seed = 0..N-1)")
    parser.add_argument("--no-smooth", action="store_true", help="skip path smoothing")
    parser.add_argument("--out", type=FsPath, default=OUT_DIR)
    parser.add_argument("--summarize-only", action="store_true", help="re-aggregate an existing runs.csv")
    args = parser.parse_args(argv)
    if hasattr(sys.stdout, "reconfigure"):  # Windows consoles default to a legacy code page
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")

    if args.summarize_only:
        runs = pd.read_csv(args.out / "runs.csv")
    else:
        jobs = [(s, p, seed) for s in args.scenarios for p in args.planners for seed in range(args.seeds)]
        rows = []
        for s, p, seed in tqdm(jobs, desc="runs"):
            rows.append(run_one(s, p, seed, smooth=not args.no_smooth))
        runs = pd.DataFrame(rows)
        args.out.mkdir(parents=True, exist_ok=True)
        runs.to_csv(args.out / "runs.csv", index=False)
        meta = {
            "date": time.strftime("%Y-%m-%d %H:%M"),
            "machine": platform.machine(), "processor": platform.processor(),
            "system": f"{platform.system()} {platform.release()}", "python": platform.python_version(),
            "scenarios": args.scenarios, "planners": args.planners, "seeds": args.seeds,
            "smoothing": not args.no_smooth, "dt": DT, "goal_tolerance": [GOAL_TOL_XY, GOAL_TOL_YAW_DEG],
        }
        (args.out / "meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    summary = write_outputs(runs, args.out)
    print(markdown_table(summary))
    print(f"-> {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
