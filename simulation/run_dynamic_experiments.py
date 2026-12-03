"""Dynamic scenarios: scenarios x planners x random starts, closed loop with re-planning.

Every run: random start (seeded, ``scenario_builder.random_start``) -> ``ReplanningExecutor``
with Pure Pursuit on the kinematic bicycle model -> events from the YAML file (driving
time) -> re-plan on blocked path / goal shift / large tracking error. Every adopted plan
(initial and re-plans) is smoothed with ``smooth_path`` as in ``run_experiments.py``
(``--no-smooth`` disables it); smoothing time counts as planning time.

The EXPECTED outcome depends on the scenario:
    * ``parallel_goal_shift``, ``perpendicular_obstacle``: park at the (final) goal
      within 0.1 m / 3 deg without touching an obstacle (real footprint);
    * ``parallel_blocked_slot``: the obstacle lands on the goal, so the task becomes
      impossible; the expected behaviour is to STOP with ``goal_in_collision`` (no crash).

Outputs (``results/dynamic/``): ``runs.csv``, ``summary.csv``, ``summary.md``, ``meta.json``.
Runs are serial so planning times are comparable (project rule: one computer).

Examples (from the repo root):
    python simulation/run_dynamic_experiments.py                     # 3 x 3 x 20 runs
    python simulation/run_dynamic_experiments.py --seeds 3 --planners hybrid_astar_c2f
    python simulation/run_dynamic_experiments.py --summarize-only
"""

from __future__ import annotations

import argparse
import json
import math
import platform
import sys
import time
from pathlib import Path as FsPath

REPO_ROOT = FsPath(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
from tqdm import tqdm  # noqa: E402

from src.common.utils import RESULTS_DIR  # noqa: E402
from src.control.pure_pursuit import PurePursuitController  # noqa: E402
from src.environment.scenario_builder import random_start  # noqa: E402
from src.metrics.metrics import final_errors, gear_changes  # noqa: E402
from src.optimization.smoothing import smooth_path  # noqa: E402
from src.planners import PLANNERS  # noqa: E402
from src.planners.replanning import ExecutionResult, ReplanningExecutor, load_dynamic_scenario  # noqa: E402

OUT_DIR = RESULTS_DIR / "dynamic"
SCENARIOS = ["dynamic/parallel_goal_shift", "dynamic/perpendicular_obstacle", "dynamic/parallel_blocked_slot"]
IMPOSSIBLE = {"dynamic/parallel_blocked_slot"}  # the event makes the task impossible by design
DEFAULT_PLANNERS = ["hybrid_astar_c2f", "rrt_star", "hybrid_astar"]
CLEARANCE_STRIDE = 2


def outcome(scenario: str, res: ExecutionResult) -> str:
    """'expected' or a short label of what went wrong."""
    last = res.replans[-1].planner_failure_reason if res.replans else ""
    if scenario in IMPOSSIBLE:
        if not res.success and res.failure_reason == "replan_failed" and last == "goal_in_collision":
            return "expected"
        return "parked_anyway" if res.success else res.failure_reason
    if res.success:
        return "expected"
    return f"{res.failure_reason}:{last}" if last else res.failure_reason


def run_one(scenario: str, planner_name: str, seed: int, smooth: bool = True, planner=None) -> dict:
    """One run; ``planner`` overrides the default ``PLANNERS[planner_name](seed=seed)``."""
    env, events = load_dynamic_scenario(scenario)
    env.start = random_start(env, np.random.default_rng(seed))
    planner = planner if planner is not None else PLANNERS[planner_name](seed=seed)
    executor = ReplanningExecutor(planner, PurePursuitController(params=env.params),
                                  smoother=smooth_path if smooth else None)
    res = executor.run(env, events)  # NOTE: modifies env (obstacles / goal)

    replans = [r for r in res.replans if r.reason != "initial"]
    initial = res.replans[0] if res.replans else None
    final = res.driven[-1][:3]
    pos, yaw = final_errors(final, res.final_goal)
    driven = res.driven[::CLEARANCE_STRIDE] + [res.driven[-1]]
    return {
        "scenario": scenario.split("/")[-1], "planner": planner_name, "seed": seed,
        "start_x": env.start[0], "start_y": env.start[1], "start_yaw_deg": math.degrees(env.start[2]),
        "outcome": outcome(scenario, res), "success": res.success, "failure_reason": res.failure_reason,
        "planner_failure_reason": res.replans[-1].planner_failure_reason if res.replans else "",
        "n_replans": res.n_replans, "n_relaxed_margin": res.n_relaxed, "smoothed": smooth,
        "replan_reasons": ";".join(r.reason for r in replans),
        "initial_planning_ms": initial.planning_time_ms if initial else math.nan,
        "replanning_ms_total": sum(r.planning_time_ms for r in replans),
        "replanning_ms_max": max((r.planning_time_ms for r in replans), default=math.nan),
        "drive_time_s": res.drive_time, "sim_time_s": res.sim_time,
        "gear_changes_driven": gear_changes(res.driven),
        "final_position_error_m": pos, "final_heading_error_deg": yaw,
        "min_clearance_m": min(env.min_clearance(p[:3]) for p in driven),
    }


# ------------------------------------------------------------------ aggregation
PLANNER_TR = {"hybrid_astar_c2f": "Hybrid A\\* (kaba→ince)", "hybrid_astar": "Hybrid A\\*", "rrt_star": "RRT\\*"}
EXPECTED_TR = {"parallel_goal_shift": "park", "perpendicular_obstacle": "park", "parallel_blocked_slot": "dur"}


def summarize(runs: pd.DataFrame) -> pd.DataFrame:
    rows = []
    for (scenario, planner), g in runs.groupby(["scenario", "planner"], sort=False):
        ok = g[g.outcome == "expected"]
        parked = ok[ok.success]
        with_replan = g[g.n_replans > 0]
        rows.append({
            "scenario": scenario, "planner": planner, "runs": len(g),
            "expected_rate": 100.0 * len(ok) / len(g),
            "replan_rate": 100.0 * len(with_replan) / len(g),
            "n_replans_mean": g.n_replans.mean(),
            "replanning_ms_median": with_replan.replanning_ms_max.median() if len(with_replan) else math.nan,
            "initial_planning_ms_median": g.initial_planning_ms.median(),
            "drive_time_s_mean": parked.drive_time_s.mean() if len(parked) else math.nan,
            "final_position_error_m": parked.final_position_error_m.mean() if len(parked) else math.nan,
            "final_heading_error_deg": parked.final_heading_error_deg.mean() if len(parked) else math.nan,
            "min_clearance_m": g.min_clearance_m.min(),
            "collisions": int((g.failure_reason == "collision").sum()),
            "failures": "; ".join(f"{k} x{v}" for k, v in g.outcome[g.outcome != "expected"].value_counts().items()),
        })
    return pd.DataFrame(rows)


def markdown_table(summary: pd.DataFrame) -> str:
    head = ["Senaryo", "Beklenen", "Planlayıcı", "Beklenen sonuç (%)", "Yeniden planlanan koşu (%)",
            "Yeniden planlama (ms, medyan)", "İlk planlama (ms, medyan)", "Konum hatası (m)",
            "Yönelim hatası (°)", "Min. mesafe (m)", "Çarpışma", "Beklenmeyen sonuçlar"]
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]

    def f(v, fmt):
        return "–" if pd.isna(v) else fmt.format(v)

    for _, r in summary.iterrows():
        lines.append("| " + " | ".join([
            r.scenario, EXPECTED_TR.get(r.scenario, "park"), PLANNER_TR.get(r.planner, r.planner),
            f(r.expected_rate, "{:.0f}"), f(r.replan_rate, "{:.0f}"), f(r.replanning_ms_median, "{:.0f}"),
            f(r.initial_planning_ms_median, "{:.0f}"), f(r.final_position_error_m, "{:.3f}"),
            f(r.final_heading_error_deg, "{:.2f}"), f(r.min_clearance_m, "{:.2f}"), str(r.collisions),
            r.failures or "–",
        ]) + " |")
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
    parser.add_argument("--out", type=FsPath, default=OUT_DIR)
    parser.add_argument("--summarize-only", action="store_true")
    parser.add_argument("--no-smooth", action="store_true", help="drive the planner's raw paths")
    args = parser.parse_args(argv)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")

    if args.summarize_only:
        runs = pd.read_csv(args.out / "runs.csv", keep_default_na=False, na_values=[""])
    else:
        jobs = [(s, p, seed) for s in args.scenarios for p in args.planners for seed in range(args.seeds)]
        runs = pd.DataFrame([run_one(s, p, seed, smooth=not args.no_smooth) for s, p, seed in tqdm(jobs, desc="runs")])
        args.out.mkdir(parents=True, exist_ok=True)
        runs.to_csv(args.out / "runs.csv", index=False)
        meta = {
            "date": time.strftime("%Y-%m-%d %H:%M"), "machine": platform.machine(),
            "processor": platform.processor(), "system": f"{platform.system()} {platform.release()}",
            "python": platform.python_version(), "scenarios": args.scenarios, "planners": args.planners,
            "seeds": args.seeds, "controller": "pure_pursuit", "smoothing": not args.no_smooth,
        }
        (args.out / "meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    summary = write_outputs(runs, args.out)
    print(markdown_table(summary))
    print(f"-> {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
