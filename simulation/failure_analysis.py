"""Failure analysis: where and why does planning fail?

Sub-commands (each writes CSV + PNG/MD into results/failure_analysis/):

    gap-sweep     parallel slot length / vehicle length, e.g. 1.05 ... 1.60
    aisle-sweep   perpendicular aisle width at a fixed stall width
    obstacle-map  a 1x1 m obstacle appears at every grid position during execution;
                  outcome per position (no effect / re-planned / goal blocked /
                  planner failed / invalid: on the vehicle)
    ablation      Hybrid A* design choices switched off one at a time, 6 scenarios
    resolution    narrow parallel slots with finer primitives: is "exhausted" a real
                  infeasibility or a discretisation artefact?
    plot          re-render all figures from the existing CSV files (no re-running)
    all           every experiment above (then the figures)

``--margin`` inflates the vehicle footprint (safety margin) for the sweeps; the default
0.1 m is the team decision of 2026-12-02 (scenario files use the same value).

The sweeps are CLOSED LOOP by default: every found path is smoothed and driven with
Pure Pursuit, exactly as in ``run_experiments.py`` (success = no contact of the real
footprint + final pose within 0.1 m / 3 deg). ``--no-track`` gives planning-only rows.
``--seeds N`` repeats every sweep point with seeds 0..N-1 (for RRT*, which is random).

Examples (from the repo root):
    python simulation/failure_analysis.py gap-sweep
    python simulation/failure_analysis.py gap-sweep --planner hybrid_astar_c2f
    python simulation/failure_analysis.py gap-sweep --planner rrt_star --seeds 10
    python simulation/failure_analysis.py obstacle-map --scenario parallel_medium --region 10 0 24 9
    python simulation/failure_analysis.py plot

Planning times are wall-clock; per the project rules, compare them only for runs made on
the same computer.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path as FsPath

REPO_ROOT = FsPath(__file__).resolve().parents[1]
for p in (REPO_ROOT, REPO_ROOT / "simulation"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
from shapely.geometry import box  # noqa: E402
from shapely.ops import unary_union  # noqa: E402
from tqdm import tqdm  # noqa: E402

from failure_plots import (  # noqa: E402
    OUTCOMES,
    aisle_sweep_figure,
    gap_sweep_figure,
    obstacle_map_figure,
    planner_compare_figure,
    save_fig,
)
from run_experiments import GOAL_TOL_XY, GOAL_TOL_YAW_DEG, track  # noqa: E402
from src.common.types import Path  # noqa: E402
from src.common.utils import RESULTS_DIR, set_seed  # noqa: E402
from src.control.pure_pursuit import PurePursuitController  # noqa: E402
from src.environment.parking_env import ParkingEnv  # noqa: E402
from src.metrics.metrics import final_errors, rms_tracking_error  # noqa: E402
from src.optimization.smoothing import smooth_path  # noqa: E402
from src.environment.scenario_builder import (  # noqa: E402
    min_parallel_slot_single_arc,
    parallel_scenario,
    perpendicular_scenario,
)
from src.planners.coarse_to_fine import CoarseToFineConfig, CoarseToFinePlanner  # noqa: E402
from src.planners.hybrid_astar import HybridAStarConfig, HybridAStarPlanner  # noqa: E402
from src.planners.replanning import ExecutorConfig, ObstacleEvent, ReplanningExecutor  # noqa: E402
from src.planners.rrt_star import RRTStarConfig, RRTStarPlanner  # noqa: E402
from src.visualization.animator import draw_env  # noqa: E402

OUT_DIR = RESULTS_DIR / "failure_analysis"
SCENARIOS = [f"{t}_{d}" for t in ("parallel", "perpendicular") for d in ("easy", "medium", "hard")]


# ---------------------------------------------------------------------- helpers
def make_planner(name: str, time_limit: float, seed: int, **overrides):
    if name == "hybrid_astar":
        return HybridAStarPlanner(HybridAStarConfig(time_limit_s=time_limit, **overrides), seed=seed)
    if name == "hybrid_astar_c2f":  # overrides apply to the fine stage
        cfg = CoarseToFineConfig(fine=HybridAStarConfig(**overrides), time_limit_s=time_limit)
        return CoarseToFinePlanner(cfg, seed=seed)
    if name == "rrt_star":
        return RRTStarPlanner(RRTStarConfig(time_limit_s=time_limit, **overrides), seed=seed)
    raise ValueError(f"unknown planner '{name}'")


def gear_changes(path: Path) -> int:
    return sum(1 for a, b in zip(path, path[1:]) if a[3] != b[3])


def path_length(path: Path) -> float:
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))


@dataclass
class PlanRow:
    success: bool
    failure_reason: str
    planning_time_ms: float
    expansions: float
    gear_changes: float
    path_length_m: float
    min_clearance_m: float
    cost: float


def evaluate_plan(env: ParkingEnv, planner, repeats: int = 1, make=None,
                  out: list | None = None) -> PlanRow:
    """Plan once for the result; with ``repeats`` > 1 the reported time is the MEDIAN of
    ``repeats`` runs (fresh planner from ``make()`` each time). Single wall-clock runs
    vary up to ~2.5x with machine load, so tables that compare times use repeats >= 3.
    If ``out`` is a list, the path of the first run (or None) is appended to it."""
    times = []
    for i in range(max(1, repeats)):
        if i > 0 and make is not None:
            planner = make()
        t0 = time.perf_counter()
        result = planner.plan(env.start, env.goal, env)
        times.append((time.perf_counter() - t0) * 1000.0)
        if i == 0:
            path, stats = result, getattr(planner, "last_stats", None)
    if out is not None:
        out.append(path)
    ms = float(np.median(times))
    nan = float("nan")
    if path is None:
        reason = getattr(stats, "failure_reason", "") or "no_path"
        return PlanRow(False, reason, ms, getattr(stats, "expansions", nan), nan, nan, nan, nan)
    clearance = min(env.min_clearance(p[:3]) for p in path[::2] + [path[-1]])
    return PlanRow(True, "", ms, getattr(stats, "expansions", nan), gear_changes(path),
                   path_length(path), clearance, getattr(stats, "cost", nan))


def save_csv(df: pd.DataFrame, name: str) -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    out = OUT_DIR / f"{name}.csv"
    df.to_csv(out, index=False)
    print(f"  -> {out.relative_to(REPO_ROOT)}")


def save_md_table(table: pd.DataFrame, name: str, index_label: str, index_fmt: str = "{}") -> None:
    lines = [f"| {index_label} | " + " | ".join(table.columns) + " |",
             "|---|" + "---|" * len(table.columns)]
    lines += [f"| {index_fmt.format(idx)} | " + " | ".join(row) + " |" for idx, row in table.iterrows()]
    out = OUT_DIR / f"{name}.md"
    out.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"  -> {out.relative_to(REPO_ROOT)}")


@dataclass
class TrackRow:
    parked: bool | float  # NaN when there was nothing to drive
    track_failure: str
    final_position_error_m: float
    final_heading_error_deg: float
    rms_tracking_error_m: float
    driven_min_clearance_m: float


def evaluate_tracking(env: ParkingEnv, path: Path | None) -> TrackRow:
    """Smooth + drive ``path`` with Pure Pursuit from ``env.start`` (same pipeline and
    success rule as ``run_experiments.run_one``). Collisions use the REAL footprint."""
    nan = float("nan")
    if path is None:
        return TrackRow(nan, "no_path", nan, nan, nan, nan)
    ref = smooth_path(path, env)
    driven, reason = track(env, ref, env.start)
    pos, yaw = final_errors(driven[-1], env.goal)
    if not reason and (pos > GOAL_TOL_XY or yaw > GOAL_TOL_YAW_DEG):
        reason = "goal_not_reached"
    clearance = min(env.min_clearance(s) for s in driven[::2] + [driven[-1]])
    return TrackRow(reason == "", reason, pos, yaw, rms_tracking_error(driven, ref), clearance)


def sweep_point(env: ParkingEnv, args, make) -> list[dict]:
    """All seeds of one sweep point: planning row (+ tracking row unless --no-track)."""
    rows = []
    for seed in range(args.seeds):
        def make_seeded(s=seed):
            return make(s)

        paths: list = []
        row = asdict(evaluate_plan(env, make_seeded(), args.repeats, make_seeded, paths))
        if not args.no_track:
            row.update(asdict(evaluate_tracking(env, paths[0])))
        rows.append({"seed": seed, **row})
    return rows


def margin_tag(margin: float) -> str:
    return f"_margin{margin:g}" if margin else ""


# ---------------------------------------------------------------- experiments
def gap_sweep(args) -> None:
    print(f"[gap-sweep] parallel slot length / vehicle length, margin {args.margin} m")
    ratios = np.round(np.arange(args.start, args.stop + 1e-9, args.step), 4)
    rows = []
    for r in tqdm(ratios):
        env = parallel_scenario(float(r))
        env.safety_margin = args.margin
        for row in sweep_point(env, args, lambda s: make_planner(args.planner, args.time_limit, s)):
            rows.append({"gap_ratio": float(r), "slot_length_m": float(r) * env.params.length,
                         "planner": args.planner, "safety_margin_m": args.margin, **row})
    save_csv(pd.DataFrame(rows), f"gap_sweep_{args.planner}{margin_tag(args.margin)}")


def aisle_sweep(args) -> None:
    print(f"[aisle-sweep] perpendicular, stall = {args.stall_ratio} x vehicle width, margin {args.margin} m")
    widths = np.round(np.arange(args.start, args.stop + 1e-9, args.step), 4)
    rows = []
    for w in tqdm(widths):
        env = perpendicular_scenario(args.stall_ratio, float(w))
        env.safety_margin = args.margin
        for row in sweep_point(env, args, lambda s: make_planner(args.planner, args.time_limit, s)):
            rows.append({"aisle_width_m": float(w), "stall_ratio": args.stall_ratio,
                         "planner": args.planner, "safety_margin_m": args.margin, **row})
    save_csv(pd.DataFrame(rows), f"aisle_sweep_{args.planner}{margin_tag(args.margin)}")


def classify(result) -> str:
    """Outcome class of one obstacle-map run (keys of ``failure_plots.OUTCOMES``)."""
    if result.failure_reason == "obstacle_on_vehicle":
        return "on_vehicle"
    if result.success:
        return "replanned_ok" if result.n_replans > 0 else "no_effect"
    last = result.replans[-1] if result.replans else None
    if last is not None and last.planner_failure_reason == "goal_in_collision":
        return "goal_blocked"  # the task itself became impossible
    if last is not None and last.planner_failure_reason == "start_in_collision":
        return "start_in_margin"  # obstacle inside the safety margin around the vehicle
    return "failed"


def obstacle_map(args) -> None:
    base = ParkingEnv.from_scenario(args.scenario)
    initial = make_planner(args.planner, args.time_limit, args.seed).plan(base.start, base.goal, base)
    if initial is None:
        raise SystemExit(f"initial plan failed on {args.scenario}")
    x0, y0, x1, y1 = args.region or base.bounds
    h = args.size / 2.0
    static = unary_union(base.obstacles)
    xs = np.arange(x0 + h, x1 - h + 1e-9, args.spacing)
    ys = np.arange(y0 + h, y1 - h + 1e-9, args.spacing)
    cells = [(float(x), float(y)) for x in xs for y in ys
             if not box(x - h, y - h, x + h, y + h).intersects(static)]
    mode = "ideal tracking" if args.no_track else "Pure Pursuit"
    print(f"[obstacle-map] {args.scenario}: {len(cells)} positions, event after {args.time} s driving ({mode})")
    rows = []
    for x, y in tqdm(cells):
        env = ParkingEnv.from_scenario(args.scenario)
        controller = None if args.no_track else PurePursuitController(params=env.params)
        executor = ReplanningExecutor(make_planner(args.planner, args.time_limit, args.seed), controller,
                                      ExecutorConfig(relax_start_margin=not args.no_relax))
        res = executor.run(env, [ObstacleEvent(args.time, box(x - h, y - h, x + h, y + h))],
                           initial_path=initial)
        replan = res.replans[-1] if res.n_replans else None
        rows.append({
            "scenario": args.scenario, "planner": args.planner, "x": x, "y": y,
            "size_m": args.size, "event_time_s": args.time, "tracking": mode, "outcome": classify(res),
            "failure_reason": res.failure_reason,
            "planner_failure_reason": replan.planner_failure_reason if replan else "",
            "replanning_time_ms": replan.planning_time_ms if replan else 0.0,
            "replan_margin_m": replan.margin_m if replan else math.nan,
            "relaxed_margin": bool(replan and replan.relaxed),
        })
    df = pd.DataFrame(rows)
    save_csv(df, f"obstacle_map_{args.scenario}_{args.planner}{'' if args.no_track else '_closedloop'}")
    counts = df.outcome.value_counts()
    print("  " + ", ".join(f"{k}={counts.get(k, 0)}" for k in OUTCOMES))


ABLATIONS = {
    "varsayılan": {},
    "başlangıçtan arama": {"search_from_goal": False},
    "0.5 m primitive": {"step_length": 0.5, "xy_resolution": 0.25, "yaw_resolution": math.radians(5.0)},
    "salt RS uzunluğu heuristic": {"cost_aware_rs_heuristic": False},
    "ilk çözümde dur": {"continue_after_solution": False},
    "mesafe cezası yok": {"clearance_cost": 0.0},
}


def ablation(args) -> None:
    print("[ablation] Hybrid A* design choices on the six scenarios")
    rows = []
    for variant, overrides in tqdm(list(ABLATIONS.items())):
        for name in SCENARIOS:
            env = ParkingEnv.from_scenario(name)

            def make(o=overrides):
                return make_planner("hybrid_astar", args.time_limit, args.seed, **o)

            rows.append({"variant": variant, "scenario": name, "repeats": args.repeats,
                         **asdict(evaluate_plan(env, make(), args.repeats, make))})
    df = pd.DataFrame(rows)
    save_csv(df, "ablation_hybrid_astar")

    def cell(r):
        if not r.success:
            return f"✗ {r.failure_reason}"
        return f"{r.planning_time_ms:.0f} ms · {int(r.gear_changes)} vites · maliyet {r.cost:.1f}"

    table = df.assign(cell=df.apply(cell, axis=1)).pivot(index="scenario", columns="variant", values="cell")
    save_md_table(table.loc[SCENARIOS, list(ABLATIONS)], "ablation_hybrid_astar", "Senaryo")


RESOLUTIONS = {  # step_length, xy_resolution, motion_resolution, yaw_resolution [deg]
    "0.2 m (varsayılan)": (0.2, 0.1, 0.1, 2.5),
    "0.1 m": (0.1, 0.05, 0.05, 1.0),
    "0.05 m": (0.05, 0.025, 0.025, 1.0),
}


def resolution(args) -> None:
    print("[resolution] narrow parallel slots with finer primitives")
    rows = []
    for r in tqdm([1.05, 1.075, 1.10, 1.125, 1.15]):
        for label, (step, xy, mres, yaw_deg) in RESOLUTIONS.items():
            env = parallel_scenario(r)
            planner = make_planner("hybrid_astar", max(args.time_limit, 60.0), args.seed,
                                   step_length=step, xy_resolution=xy, motion_resolution=mres,
                                   yaw_resolution=math.radians(yaw_deg))
            rows.append({"gap_ratio": r, "primitive": label, **asdict(evaluate_plan(env, planner))})
    df = pd.DataFrame(rows)
    save_csv(df, "resolution_hybrid_astar")

    def cell(row):
        if not row.success:
            return f"✗ {row.failure_reason} ({int(row.expansions)} genişleme)"
        return f"✓ {int(row.gear_changes)} vites, {row.planning_time_ms:.0f} ms"

    table = df.assign(cell=df.apply(cell, axis=1)).pivot(index="gap_ratio", columns="primitive", values="cell")
    save_md_table(table[list(RESOLUTIONS)], "resolution_hybrid_astar", "Boşluk oranı", "{:.3f}")


# ---------------------------------------------------------------------- figures
def plot_all(args) -> None:
    """Re-render every figure from the CSV files that exist."""
    print("[plot] figures from CSV")
    bound = min_parallel_slot_single_arc() / 4.5
    for csv in sorted(OUT_DIR.glob("gap_sweep_*.csv")):
        save_fig(gap_sweep_figure(pd.read_csv(csv), bound), csv.with_suffix(".png"))
    for csv in sorted(OUT_DIR.glob("aisle_sweep_*.csv")):
        save_fig(aisle_sweep_figure(pd.read_csv(csv)), csv.with_suffix(".png"))
    for kind, x, xlabel, vline in (
        ("gap_sweep", "gap_ratio", "Boşluk uzunluğu / araç boyu", (bound, "tek yay sınırı")),
        ("aisle_sweep", "aisle_width_m", "Koridor genişliği [m]", None),
    ):
        frames = [pd.read_csv(c) for c in sorted(OUT_DIR.glob(f"{kind}_*_margin0.1.csv"))]
        frames = [f for f in frames if "parked" in f.columns]
        if len(frames) >= 2:
            save_fig(planner_compare_figure(pd.concat(frames), x, xlabel, vline),
                     OUT_DIR / f"{kind}_compare_margin0.1.png")
    for csv in sorted(OUT_DIR.glob("obstacle_map_*.csv")):
        df = pd.read_csv(csv)
        scenario, planner = df.scenario.iloc[0], df.planner.iloc[0]
        env = ParkingEnv.from_scenario(scenario)
        initial = make_planner(planner, args.time_limit, args.seed).plan(env.start, env.goal, env)
        save_fig(obstacle_map_figure(df, env, initial, draw_env), csv.with_suffix(".png"))


# ------------------------------------------------------------------------ CLI
def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("command", choices=["gap-sweep", "aisle-sweep", "obstacle-map", "ablation",
                                       "resolution", "plot", "all"])
    p.add_argument("--planner", default="hybrid_astar", choices=["hybrid_astar", "hybrid_astar_c2f", "rrt_star"])
    p.add_argument("--seed", type=int, default=0, help="seed of single-run commands")
    p.add_argument("--seeds", type=int, default=1, help="sweeps: seeds 0..N-1 per point")
    p.add_argument("--no-track", action="store_true", help="sweeps: planning only, no Pure Pursuit")
    p.add_argument("--time-limit", type=float, default=10.0, help="per planning call [s]")
    p.add_argument("--margin", type=float, default=0.1, help="safety margin for sweeps [m]")
    p.add_argument("--repeats", type=int, default=3,
                   help="timing repeats (median) for ablation and aisle-sweep")
    p.add_argument("--gap-repeats", type=int, default=1, help="timing repeats for gap-sweep")
    p.add_argument("--start", type=float, default=None)
    p.add_argument("--stop", type=float, default=None)
    p.add_argument("--step", type=float, default=None)
    p.add_argument("--stall-ratio", type=float, default=1.4)
    p.add_argument("--scenario", default="parallel_medium")
    p.add_argument("--time", type=float, default=1.0, help="obstacle event (driving) time [s]")
    p.add_argument("--no-relax", action="store_true",
                   help="obstacle-map: do not relax the safety margin at the start pose (old behaviour)")
    p.add_argument("--size", type=float, default=1.0, help="obstacle edge length [m]")
    p.add_argument("--spacing", type=float, default=0.5, help="obstacle grid spacing [m]")
    p.add_argument("--region", type=float, nargs=4, default=None, metavar=("X0", "Y0", "X1", "Y1"))
    args = p.parse_args(argv)
    set_seed(args.seed)

    def with_defaults(**defaults) -> argparse.Namespace:
        d = vars(args).copy()
        d.update({k: v for k, v in defaults.items() if d.get(k) is None})
        return argparse.Namespace(**d)

    cmd = args.command
    if cmd in ("gap-sweep", "all"):
        gap_args = with_defaults(start=1.05, stop=1.60, step=0.025)
        gap_args.repeats = args.gap_repeats  # parallel plans are fast; timing is not the point
        gap_sweep(gap_args)
    if cmd in ("aisle-sweep", "all"):
        aisle_sweep(with_defaults(start=3.5, stop=8.0, step=0.25))
    if cmd in ("obstacle-map", "all"):
        obstacle_map(args)
    if cmd in ("ablation", "all"):
        ablation(args)
    if cmd in ("resolution", "all"):
        resolution(args)
    if cmd in ("plot", "all") or cmd in ("gap-sweep", "aisle-sweep", "obstacle-map"):
        plot_all(args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
