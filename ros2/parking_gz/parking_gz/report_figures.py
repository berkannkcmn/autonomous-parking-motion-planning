"""Figures for docs/gazebo_dogrulama.md from results/gazebo/runs.csv (and one recorded run).

    ros2 run parking_gz report_figures --runs results/gazebo/runs.csv --out docs/figures \
        [--map-run /root/parking_gz_work/rec/paralel]

gazebo_basari.png      success rate per scenario: 2D / Gazebo level 1 / lidar, per planner
gazebo_planlama.png    median planning time per scenario (log scale), same grouping
gazebo_harita.png      the car's lidar map at four moments of one run
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import numpy as np

SCEN = [f"{t}_{d}" for t in ("parallel", "perpendicular") for d in ("easy", "medium", "hard")]
SCEN_TR = {"parallel_easy": "paralel\nkolay", "parallel_medium": "paralel\norta", "parallel_hard": "paralel\nzor",
           "perpendicular_easy": "dik\nkolay", "perpendicular_medium": "dik\norta", "perpendicular_hard": "dik\nzor"}
WORLDS = [("2d", "2D (kinematik)", "#257de0"), ("gz1", "Gazebo, Seviye 1", "#f47230"),
          ("gz2", "Gazebo, LiDAR", "#00b894")]  # validated categorical slots 1-3 (dataviz default palette)
PLANNERS = [("hybrid_astar_c2f", "Hybrid A* (kaba→ince)"), ("rrt_star", "RRT*")]
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"


def _style(ax):
    for s in ("top", "right", "left"):
        ax.spines[s].set_visible(False)
    ax.spines["bottom"].set_color("#bbbbbb")
    ax.tick_params(which="both", colors=TEXT2, labelsize=9, length=0)
    ax.yaxis.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)


def grouped(rows, value, ylabel, title, out: Path, log=False, label_fmt=None, label_if=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 2, figsize=(11, 3.8), sharey=True)
    x = np.arange(len(SCEN))
    bw = 0.26
    for ax, (planner, plabel) in zip(axes, PLANNERS):
        for i, (world, wlabel, col) in enumerate(WORLDS):
            vals = [value([r for r in rows if r["scenario"] == s and r["planner"] == planner and r["world"] == world])
                    for s in SCEN]
            xs = x + (i - 1) * (bw + 0.02)  # 2-unit gap between adjacent bars
            bars = ax.bar(xs, vals, bw, color=col, label=wlabel, linewidth=0)
            for b, v in zip(bars, vals):
                if label_if is None or label_if(world, v):
                    ax.text(b.get_x() + b.get_width() / 2, v * (1.15 if log else 1) + (0 if log else 2),
                            label_fmt(v), ha="center", va="bottom", fontsize=8, color=TEXT)
        ax.set_xticks(x, [SCEN_TR[s] for s in SCEN])
        ax.set_title(plabel, fontsize=11, color=TEXT, loc="left")
        _style(ax)
        if log:
            ax.set_yscale("log")
    axes[0].set_ylabel(ylabel, color=TEXT2, fontsize=9)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper right", ncol=3, frameon=False, fontsize=9, labelcolor=TEXT)
    fig.suptitle(title, x=0.01, ha="left", fontsize=12, color=TEXT)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=130)
    plt.close(fig)
    print("->", out)


def map_figure(run_dir: Path, out: Path):
    import cv2
    from parking_gz.record_video import MapPanel, Run, Text
    run = Run(run_dir)
    panel = MapPanel(run, 900)
    t0, t1 = run.snap_t[0], run.snap_t[-1]
    times = [t0 + f * (t1 - t0) for f in (0.08, 0.35, 0.65, 0.99)]
    tiles = []
    for t in times:
        txt = Text()
        txt.add(f"t = {t - t0:.0f} s  ·  {run.phase(t)}", (12, 12), 26, bold=True)
        tiles.append(txt.render(panel.draw(t)))
    pad = np.full((tiles[0].shape[0], 12, 3), 255, np.uint8)
    top = np.hstack([tiles[0], pad, tiles[1]])
    bot = np.hstack([tiles[2], pad, tiles[3]])
    sheet = np.vstack([top, np.full((12, top.shape[1], 3), 255, np.uint8), bot])
    sheet = cv2.resize(sheet, (1400, int(sheet.shape[0] * 1400 / sheet.shape[1])), interpolation=cv2.INTER_AREA)
    cv2.imwrite(str(out), sheet)
    print("->", out)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--map-run", type=Path)
    args, _ = ap.parse_known_args(argv)
    rows = list(csv.DictReader(args.runs.open()))

    def rate(g):
        return 100.0 * sum(r["success"] == "True" for r in g) / max(len(g), 1)

    def med_plan(g):
        v = [float(r["planning_time_ms"]) for r in g if r["planning_time_ms"] not in ("", "None")]
        return float(np.median(v)) if v else np.nan

    grouped(rows, rate, "başarı (%)", "Başarı oranı: aynı rastgele başlangıçlar, üç ortam (5 başlangıç / senaryo)",
            args.out / "gazebo_basari.png", label_fmt=lambda v: f"{v:.0f}", label_if=lambda w, v: v < 100)
    grouped(rows, med_plan, "planlama süresi, medyan (ms, log)",
            "Planlama süresi: LiDAR haritasında artıyor, en çok RRT*'ta (etiket: LiDAR)",
            args.out / "gazebo_planlama.png", log=True, label_if=lambda w, v: w == "gz2",
            label_fmt=lambda v: f"{v / 1000:.1f} s" if v >= 1000 else f"{v:.0f} ms")
    if args.map_run:
        map_figure(args.map_run, args.out / "gazebo_harita.png")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
