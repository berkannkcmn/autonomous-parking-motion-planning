"""Why RRT* fails in the narrowest parallel slot (parallel_hard, gap ratio 1.3).

Runs RRT* from the experiments' random starts (``random_start(env, rng(seed))``, as in
run_experiments / gz_experiments) with one setting changed at a time and reports success, median
planning time and the tree size per start. Tree size = nodes added to the tree (one target
connection attempt per added node: ``PlanStats.analytic_attempts``).

    python simulation/rrt_narrow_gap.py [--scenario parallel_hard] [--seeds 5]

Interpretation (2026-12-11, docs/basarisizlik_analizi.md section 7.5): on the failing starts the
tree stays at a handful of nodes; neither more iterations nor any of the sampling settings below
lets it out of the slot.
"""

from __future__ import annotations

import argparse
import dataclasses
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from src.environment.parking_env import ParkingEnv  # noqa: E402
from src.environment.scenario_builder import random_start  # noqa: E402
from src.planners.rrt_star import RRTStarConfig, RRTStarPlanner  # noqa: E402

VARIANTS: dict[str, dict] = {
    "varsayılan": {},
    "10 000 iterasyon (30 s)": {"max_iterations": 10_000, "time_limit_s": 30.0},
    "curvature_scale 1.0": {"curvature_scale": 1.0},
    "ağaç başlangıçtan": {"search_from_goal": False},
    "yerel örnek σ 0.5 m / 10°": {"local_sigma_xy": 0.5, "local_sigma_yaw": math.radians(10)},
    "max_extend 1.0 m": {"max_extend": 1.0},
}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", default="parallel_hard")
    ap.add_argument("--seeds", type=int, default=5)
    args = ap.parse_args(argv)
    base = RRTStarConfig()
    print(f"| Değişiklik | Başarı | Medyan süre (ms) | Ağaç düğümü (seed 0..{args.seeds - 1}) |")
    print("|---|---|---|---|")
    for name, kw in VARIANTS.items():
        ok, ms, nodes = 0, [], []
        for seed in range(args.seeds):
            env = ParkingEnv.from_scenario(args.scenario)
            start = random_start(env, np.random.default_rng(seed))
            planner = RRTStarPlanner(dataclasses.replace(base, **kw), seed=seed)
            path = planner.plan(start, env.goal, env)
            ok += path is not None
            ms.append(planner.last_stats.time_ms)
            nodes.append(f"{planner.last_stats.analytic_attempts}{'' if path else '✗'}")
        print(f"| {name} | {ok}/{args.seeds} | {np.median(ms):.0f} | {', '.join(nodes)} |", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
