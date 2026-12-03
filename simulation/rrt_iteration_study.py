"""Does RRT* fail for lack of iterations? Same runs with different ``max_iterations``.

Two settings where RRT* fails with ``max_iterations`` at the default 3000:
    * gap sweep (planning only, 0.1 m margin): parallel slots with gap ratio 1.275 ... 1.375,
      where RRT* plans in 60-90 % of the seeds;
    * ``dynamic/parallel_goal_shift`` (closed loop, re-planning), where 5/20 runs failed.

The 10 s time limit stays as it is, so a larger iteration budget can also end in
``timeout``. Runs are serial (planning times are compared, project rule: one computer).

Outputs (``results/rrt_iterations/``): ``gap.csv``, ``dynamic.csv``, ``summary.md``.

Examples (from the repo root):
    python simulation/rrt_iteration_study.py                       # 3000 vs 10000
    python simulation/rrt_iteration_study.py --iterations 3000 6000 10000 --seeds 5
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path as FsPath

REPO_ROOT = FsPath(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import pandas as pd  # noqa: E402
from tqdm import tqdm  # noqa: E402

from simulation.run_dynamic_experiments import run_one  # noqa: E402
from src.common.utils import RESULTS_DIR  # noqa: E402
from src.environment.scenario_builder import parallel_scenario  # noqa: E402
from src.planners.rrt_star import RRTStarConfig, RRTStarPlanner  # noqa: E402

OUT_DIR = RESULTS_DIR / "rrt_iterations"
GAP_RATIOS = [1.275, 1.3, 1.325, 1.35, 1.375]
MARGIN = 0.1


def gap_run(ratio: float, iterations: int, seed: int) -> dict:
    env = parallel_scenario(ratio)
    env.safety_margin = MARGIN
    planner = RRTStarPlanner(RRTStarConfig(max_iterations=iterations), seed=seed)
    t0 = time.perf_counter()
    path = planner.plan(env.start, env.goal, env)
    ms = (time.perf_counter() - t0) * 1000.0
    st = planner.last_stats
    return {"gap_ratio": ratio, "max_iterations": iterations, "seed": seed, "success": path is not None,
            "failure_reason": st.failure_reason, "iterations": st.expansions, "planning_time_ms": ms,
            "cost": st.cost if path is not None else float("nan")}


def dynamic_run(iterations: int, seed: int) -> dict:
    planner = RRTStarPlanner(RRTStarConfig(max_iterations=iterations), seed=seed)
    row = run_one("dynamic/parallel_goal_shift", "rrt_star", seed, planner=planner)
    return {"max_iterations": iterations, **row}


def summary_md(gap: pd.DataFrame, dyn: pd.DataFrame) -> str:
    lines = ["### Boşluk oranı (yalnız planlama, 0.1 m pay)", "",
             "| İterasyon sınırı | Boşluk oranı | Yol bulundu (%) | Planlama süresi (ms, medyan, başarılı) | Başarısızlık nedenleri |",
             "|---|---|---|---|---|"]
    for (it, r), g in gap.groupby(["max_iterations", "gap_ratio"]):
        ok = g[g.success]
        fails = "; ".join(f"{k} x{v}" for k, v in g.failure_reason[~g.success].value_counts().items()) or "–"
        med = f"{ok.planning_time_ms.median():.0f}" if len(ok) else "–"
        lines.append(f"| {it} | {r:.3f} | {100 * len(ok) / len(g):.0f} | {med} | {fails} |")
    lines += ["", "### parallel_goal_shift (kapalı döngü, yeniden planlama)", "",
              "| İterasyon sınırı | Park etti (%) | İlk planlama (ms, medyan) | Yeniden planlama (ms, medyan) | Beklenmeyen sonuçlar |",
              "|---|---|---|---|---|"]
    for it, g in dyn.groupby("max_iterations"):
        fails = "; ".join(f"{k} x{v}" for k, v in g.outcome[g.outcome != "expected"].value_counts().items()) or "–"
        rp = g[g.n_replans > 0].replanning_ms_max.median()
        lines.append(f"| {it} | {100 * (g.outcome == 'expected').mean():.0f} | "
                     f"{g.initial_planning_ms.median():.0f} | {rp:.0f} | {fails} |")
    return "\n".join(lines) + "\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--iterations", type=int, nargs="+", default=[3000, 10000])
    parser.add_argument("--seeds", type=int, default=10, help="gap sweep seeds (0..N-1)")
    parser.add_argument("--dynamic-seeds", type=int, default=20, help="goal-shift seeds (0..N-1)")
    parser.add_argument("--out", type=FsPath, default=OUT_DIR)
    args = parser.parse_args(argv)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")

    gap_jobs = [(r, it, s) for it in args.iterations for r in GAP_RATIOS for s in range(args.seeds)]
    gap = pd.DataFrame([gap_run(*j) for j in tqdm(gap_jobs, desc="gap")])
    dyn_jobs = [(it, s) for it in args.iterations for s in range(args.dynamic_seeds)]
    dyn = pd.DataFrame([dynamic_run(*j) for j in tqdm(dyn_jobs, desc="goal_shift")])

    args.out.mkdir(parents=True, exist_ok=True)
    gap.to_csv(args.out / "gap.csv", index=False)
    dyn.to_csv(args.out / "dynamic.csv", index=False)
    md = summary_md(gap, dyn)
    (args.out / "summary.md").write_text(md, encoding="utf-8")
    print(md)
    print(f"-> {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
