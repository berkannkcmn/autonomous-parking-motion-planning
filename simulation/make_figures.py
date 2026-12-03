"""README figures and GIFs (written to ``assets/``).

Sub-commands:
    gifs        small animated GIFs: parallel_hard, perpendicular_hard (Hybrid A* coarse-to-fine
                + smoothing + Pure Pursuit) and two dynamic scenarios (re-planning, failure)
    overview    the six scenarios in one figure: planned path (forward / reverse) + driven path
    compare     experiment matrix (results/experiments/runs.csv): success rate and planning time
    close-call  the closest pass found in the failure analysis (perpendicular, 3.5 m aisle)
    all         everything above

Examples (from the repo root):
    python simulation/make_figures.py all
    python simulation/make_figures.py gifs --stride 4

GIFs are kept small on purpose (repo rule): every ``--stride``-th simulation step, low dpi.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path as FsPath

REPO_ROOT = FsPath(__file__).resolve().parents[1]
for p in (REPO_ROOT, REPO_ROOT / "simulation"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
from matplotlib.patches import Polygon as MplPolygon  # noqa: E402
from shapely.ops import nearest_points, unary_union  # noqa: E402

from failure_plots import AXIS, INK, INK_2, PLANNER_COLORS, STYLE, pretty, save_fig  # noqa: E402
from run_demo import track  # noqa: E402
from run_dynamic_demo import overlay_from_result  # noqa: E402
from src.common.types import Path  # noqa: E402
from src.common.utils import REPO_ROOT as ROOT  # noqa: E402
from src.common.utils import RESULTS_DIR, set_seed  # noqa: E402
from src.control.pure_pursuit import PurePursuitController  # noqa: E402
from src.environment.parking_env import ParkingEnv  # noqa: E402
from src.environment.scenario_builder import perpendicular_scenario  # noqa: E402
from src.metrics.metrics import gear_changes, min_clearance_along  # noqa: E402
from src.optimization.smoothing import smooth_path  # noqa: E402
from src.planners import PLANNERS  # noqa: E402
from src.planners.replanning import ReplanningExecutor, load_dynamic_scenario  # noqa: E402
from src.vehicle.footprint import vehicle_polygon  # noqa: E402
from src.visualization.animator import animate_path, draw_env  # noqa: E402

ASSETS = ROOT / "assets"
SCENARIOS = [f"{t}_{d}" for t in ("parallel", "perpendicular") for d in ("easy", "medium", "hard")]
MAIN_PLANNER = "hybrid_astar_c2f"
FORWARD = "#257de0"  # categorical slot 1
REVERSE = "#f47230"  # categorical slot 2
CRITICAL = "#dc3c3d"


def plan_and_drive(env: ParkingEnv, planner: str = MAIN_PLANNER, seed: int = 0) -> tuple[Path, Path]:
    """Plan from ``env.start``, smooth, drive with Pure Pursuit. Returns (reference, driven)."""
    ref = PLANNERS[planner](seed=seed).plan(env.start, env.goal, env)
    if ref is None:
        raise RuntimeError(f"{planner} found no path on {env.name}")
    ref = smooth_path(ref, env)
    return ref, track(env, ref, dt=0.1)


def _gif_view(env: ParkingEnv, driven: Path, extra=()) -> dict:
    """Zoomed view (where the vehicle moves) and a figure size with the same aspect."""
    xs = [p[0] for p in driven] + [env.spot.center[0]] + [x for x, _ in extra]
    x0, x1 = min(xs) - 5.0, max(xs) + 5.0
    y0 = env.bounds[1] - 0.5
    y1 = min(env.bounds[3] + 0.5, max(p[1] for p in driven) + 4.0)
    w = 7.5
    return {"view": (x0, x1, y0, y1), "figsize": (w, w * (y1 - y0) / (x1 - x0) + 0.9)}


def _stride(args, n: int) -> int:
    return max(1, min(args.stride, n // 40))  # short runs keep enough frames


# ------------------------------------------------------------------------ GIFs
def gifs(args) -> None:
    for name in ("parallel_hard", "perpendicular_hard"):
        env = ParkingEnv.from_scenario(name)
        ref, driven = plan_and_drive(env)
        title = f"{name} | Hybrid A* (kaba→ince) + Pure Pursuit"
        animate_path(env, driven, reference=ref, title=title, save_path=ASSETS / f"{name}.gif",
                     show=False, frame_stride=_stride(args, len(driven)), dpi=args.dpi,
                     **_gif_view(env, driven))

    for name, label in (("perpendicular_obstacle", "yeni engel → yeniden planlama"),
                        ("parallel_blocked_slot", "park yeri kapandı → görev imkânsız")):
        env, events = load_dynamic_scenario(f"dynamic/{name}")
        goal = env.goal
        executor = ReplanningExecutor(PLANNERS[MAIN_PLANNER](seed=0), PurePursuitController(params=env.params))
        res = executor.run(env, events)
        status = "park etti" if res.success else f"BAŞARISIZ ({res.failure_reason})"
        animate_path(env, res.driven, title=f"{name} | {label} | {status}",
                     save_path=ASSETS / f"dynamic_{name}.gif", show=False,
                     overlay=overlay_from_result(res, goal), frame_stride=_stride(args, len(res.driven)),
                     dpi=args.dpi, **_gif_view(env, res.driven, [g[:2] for g in [goal]]))
    for gif in sorted(ASSETS.glob("*.gif")):
        print(f"  {gif.name}: {gif.stat().st_size / 1024:.0f} KiB")


# -------------------------------------------------------------------- overview
def _plot_by_direction(ax, path: Path, **kw) -> None:
    """Draw a path with one colour per driving direction (identity: forward / reverse)."""
    start = 0
    for i in range(1, len(path) + 1):
        if i == len(path) or path[i][3] != path[start][3]:
            seg = path[start:i + 1] if i < len(path) else path[start:i]
            ax.plot([p[0] for p in seg], [p[1] for p in seg],
                    color=FORWARD if path[start][3] >= 0 else REVERSE, **kw)
            start = i


def overview(args) -> None:
    with plt.rc_context(STYLE):
        fig, axes = plt.subplots(2, 3, figsize=(15, 7.6), gridspec_kw={"hspace": 0.25, "wspace": 0.08})
        for ax, name in zip(axes.flat, SCENARIOS):
            env = ParkingEnv.from_scenario(name)
            ref, driven = plan_and_drive(env)
            draw_env(ax, env)
            for state in driven[:: max(1, len(driven) // 6)]:
                ax.add_patch(MplPolygon(list(vehicle_polygon(state[:3], env.params).exterior.coords),
                                        fill=False, edgecolor=AXIS, lw=0.8))
            _plot_by_direction(ax, ref, lw=2.2)
            ax.plot([p[0] for p in driven], [p[1] for p in driven], color=INK, lw=0.9, ls=(0, (2, 2)))
            clearance = min_clearance_along(driven[::2], env)
            ax.set_title(f"{name}  ·  {gear_changes(ref)} vites  ·  min. mesafe {clearance:.2f} m",
                         loc="left", fontsize=10)
            xs = [p[0] for p in driven] + [env.spot.center[0]]
            ax.set_xlim(min(xs) - 5.0, max(xs) + 5.0)  # zoom to where the vehicle moves
            ax.set_xlabel("")
            ax.set_ylabel("")
            ax.grid(False)
        handles = [plt.Line2D([], [], color=FORWARD, lw=2.2, label="plan: ileri"),
                   plt.Line2D([], [], color=REVERSE, lw=2.2, label="plan: geri"),
                   plt.Line2D([], [], color=INK, lw=0.9, ls=(0, (2, 2)), label="sürülen (Pure Pursuit)")]
        fig.legend(handles=handles, loc="lower center", ncol=3, bbox_to_anchor=(0.5, 0.0))
        fig.suptitle("Altı senaryo: Hybrid A* (kaba→ince) + smoothing + Pure Pursuit (0.1 m güvenlik payı)",
                     x=0.125, ha="left", color=INK)
        save_fig(fig, ASSETS / "scenarios_overview.png")


# --------------------------------------------------------------------- compare
def compare(args) -> None:
    runs = pd.read_csv(RESULTS_DIR / "experiments" / "runs.csv")
    planners = [p for p in ("hybrid_astar_c2f", "hybrid_astar", "rrt_star") if p in set(runs.planner)]
    n_seeds = runs.groupby(["scenario", "planner"]).size().max()
    x = np.arange(len(SCENARIOS))
    width = 0.8 / len(planners)
    with plt.rc_context(STYLE):
        fig, (top, bottom) = plt.subplots(2, 1, figsize=(10, 7), sharex=True, gridspec_kw={"hspace": 0.1})
        for k, planner in enumerate(planners):
            g = runs[runs.planner == planner].groupby("scenario")
            rate = 100.0 * g.success.mean().reindex(SCENARIOS)
            t = g.planning_time_ms.quantile([0.25, 0.5, 0.75]).unstack().reindex(SCENARIOS) / 1000.0
            off = x + (k - (len(planners) - 1) / 2) * width
            color = PLANNER_COLORS[planner]
            bars = top.bar(off, rate, width * 0.9, color=color, label=pretty(planner))
            for b, v in zip(bars, rate):
                if v < 100:
                    top.annotate(f"{v:.0f}", (b.get_x() + b.get_width() / 2, v), xytext=(0, 2),
                                 textcoords="offset points", ha="center", va="bottom", fontsize=8, color=INK_2)
            bottom.errorbar(off, t[0.5], yerr=[t[0.5] - t[0.25], t[0.75] - t[0.5]], fmt="o", ms=6,
                            color=color, ecolor=color, elinewidth=1.5, capsize=0, label=pretty(planner))
        top.set_ylim(0, 108)
        top.set_ylabel("Başarı [%]")
        top.set_title(f"Deney matrisi: senaryo başına {n_seeds} rastgele başlangıç (kapalı döngü)", loc="left")
        top.legend(loc="lower left", bbox_to_anchor=(0.0, 1.0), ncol=len(planners))
        top.set_title(top.get_title(loc="left"), loc="left", pad=28)
        bottom.set_yscale("log")
        bottom.set_yticks([0.05, 0.1, 0.2, 0.5, 1, 2, 5], ["0.05", "0.1", "0.2", "0.5", "1", "2", "5"])
        bottom.minorticks_off()
        bottom.set_ylabel("Planlama süresi [s]\n(medyan, çeyrekler arası)")
        bottom.set_xticks(x, [s.replace("_", "\n") for s in SCENARIOS])
        for ax in (top, bottom):
            ax.grid(axis="x", visible=False)
        save_fig(fig, ASSETS / "experiment_comparison.png")


# ------------------------------------------------------------------ close call
def close_call(args) -> None:
    env = perpendicular_scenario(1.4, 3.5)
    env.safety_margin = 0.1
    ref, driven = plan_and_drive(env)
    obstacles = unary_union(env.obstacles)
    clear = [env.min_clearance(s[:3]) for s in driven]
    i = int(np.argmin(clear))
    fp = vehicle_polygon(driven[i][:3], env.params)
    a, b = nearest_points(fp, obstacles.union(env._walls))
    with plt.rc_context(STYLE):
        fig, ax = plt.subplots(figsize=(9, 5.2))
        draw_env(ax, env)
        _plot_by_direction(ax, ref, lw=2.2)
        ax.plot([p[0] for p in driven], [p[1] for p in driven], color=INK, lw=0.9, ls=(0, (2, 2)))
        ax.add_patch(MplPolygon(list(fp.exterior.coords), fill=False, edgecolor=CRITICAL, lw=2))
        ax.plot([a.x, b.x], [a.y, b.y], color=CRITICAL, lw=2)
        ax.plot([b.x], [b.y], marker="o", ms=9, mfc="none", mec=CRITICAL, mew=2)
        ax.annotate(f"en yakın geçiş: {100 * clear[i]:.1f} cm\n"
                    f"(planlanan yolda {100 * min_clearance_along(ref, env):.1f} cm)",
                    xy=(b.x, b.y), xytext=(env.spot.center[0] - 8.5, 2.6), textcoords="data", color=INK,
                    bbox=dict(boxstyle="round", fc="white", ec=AXIS),
                    arrowprops=dict(arrowstyle="-", color=INK_2, lw=0.8))
        ax.set_xlim(env.spot.center[0] - 9, env.spot.center[0] + 9)
        ax.grid(False)
        ax.set_title(f"Dik park, 3.5 m koridor: {gear_changes(ref)} vites değişimi, araç park etti ama "
                     f"güvenlik payı neredeyse tükendi", loc="left", fontsize=10)
        handles = [plt.Line2D([], [], color=FORWARD, lw=2.2, label="plan: ileri"),
                   plt.Line2D([], [], color=REVERSE, lw=2.2, label="plan: geri"),
                   plt.Line2D([], [], color=INK, lw=0.9, ls=(0, (2, 2)), label="sürülen"),
                   plt.Line2D([], [], color=CRITICAL, lw=2, label="en yakın an")]
        ax.legend(handles=handles, loc="upper left", bbox_to_anchor=(1.01, 1.0))
        save_fig(fig, ASSETS / "close_call_aisle_3.5m.png")


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("command", choices=["gifs", "overview", "compare", "close-call", "all"])
    p.add_argument("--stride", type=int, default=4, help="GIF: every n-th simulation step")
    p.add_argument("--dpi", type=int, default=80, help="GIF resolution")
    args = p.parse_args(argv)
    set_seed(0)
    ASSETS.mkdir(parents=True, exist_ok=True)
    if args.command in ("overview", "all"):
        overview(args)
    if args.command in ("compare", "all"):
        compare(args)
    if args.command in ("close-call", "all"):
        close_call(args)
    if args.command in ("gifs", "all"):
        gifs(args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
