"""One-image maneuver summary of three recorded runs (first run full width, two below).

    ros2 run parking_gz maneuver_figure out.png --run <rec dir> "Paralel park" \\
        --run <rec dir> "Dik park" --run <rec dir> "Açılı park"

Car outlines every SPACING metres driven and at every gear change (light = earlier, dark = later),
forward green / reverse orange, plus the rear-axle trace. Data: each run's trace.json
(driven rear-axle poses with direction, true obstacles, goal), as written by record_video runs.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402
from matplotlib.patches import Polygon as MplPolygon  # noqa: E402

from parking_gz.common import add_repo_to_path  # noqa: E402

FWD, REV, GOAL = "#00a884", "#f47230", "#e0b000"  # as in the videos
INK, MUTED = "#1f2430", "#5b6170"
OBST, OBST_EDGE = "#c9cdd4", "#8a909b"
SPACING = 1.0  # [m] between drawn outlines


def load(run_dir: Path):
    t = json.loads((run_dir / "trace.json").read_text())
    d = [tuple(p) for p in t["driven"]]
    # drop the standing-still samples before the car starts
    i0 = next((i for i in range(1, len(d)) if math.hypot(d[i][0] - d[0][0], d[i][1] - d[0][1]) > 0.02), 1)
    return t, d[i0 - 1:]


def outline_indices(d) -> list[int]:
    sel, acc = [0], 0.0
    for i in range(1, len(d)):
        acc += math.hypot(d[i][0] - d[i - 1][0], d[i][1] - d[i - 1][1])
        gear = d[i][3] != d[i - 1][3]
        if acc >= SPACING or (gear and acc > 0.3):
            sel.append(i - 1 if gear else i)
            acc = 0.0
    if sel[-1] != len(d) - 1:
        sel.append(len(d) - 1)
    return sel


def draw_run(ax, run_dir: Path, title: str, poly_of) -> None:
    t, d = load(run_dir)
    dirs = [p[3] for p in d]
    gears = sum(a != b for a, b in zip(dirs, dirs[1:]) if a != 0 and b != 0)
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(d, d[1:]))
    for poly in t["world"]:
        ax.add_patch(MplPolygon(poly, facecolor=OBST, edgecolor=OBST_EDGE, lw=0.8))
    ax.add_patch(MplPolygon(poly_of(t["goal"]), fill=False, edgecolor=GOAL, lw=1.8, ls="--", zorder=9))
    sel = outline_indices(d)
    for m, i in enumerate(sel):
        c = FWD if d[i][3] > 0 else REV
        a = 0.08 + 0.32 * m / max(1, len(sel) - 1)
        last = i == len(d) - 1
        ax.add_patch(MplPolygon(poly_of(d[i][:3]), facecolor=matplotlib.colors.to_rgba(c, 0.55 if last else a),
                                edgecolor=matplotlib.colors.to_rgba(c, 1.0 if last else 0.25 + a),
                                lw=1.6 if last else 0.6, zorder=6 if last else 3))
    xy = np.array([p[:2] for p in d])
    start = 0
    for i in range(1, len(d) + 1):  # rear-axle trace, split into forward / reverse runs
        if i == len(d) or d[i][3] != d[start][3]:
            seg = xy[max(0, start - 1):i]
            ax.plot(seg[:, 0], seg[:, 1], color=FWD if d[start][3] > 0 else REV, lw=2.0, zorder=7)
            start = i
    ax.plot(*xy[0], "o", color=INK, ms=5, zorder=8)
    pts = np.vstack([np.array(poly_of(p[:3])) for p in d[::5]])
    lo, hi = pts.min(0) - 2.0, pts.max(0) + 2.0
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for s in ax.spines.values():
        s.set_color("#d5d8de")
    ax.set_title(title, fontsize=15, weight="bold", color=INK, loc="left")
    ax.text(0.0, -0.06, f"{gears} vites değişimi · {length:.1f} m yol", transform=ax.transAxes,
            fontsize=12, color=MUTED, va="top")


def figure(runs: list[tuple[Path, str]], out: Path) -> int:
    add_repo_to_path()
    from src.vehicle.footprint import vehicle_polygon
    from src.vehicle.params import DEFAULT_PARAMS

    def poly_of(state):
        return list(vehicle_polygon(tuple(state), DEFAULT_PARAMS).exterior.coords)

    fig = plt.figure(figsize=(14, 11), dpi=150)
    gs = fig.add_gridspec(2, 2, height_ratios=[1.0, 1.25])
    axes = [fig.add_subplot(gs[0, :]), fig.add_subplot(gs[1, 0]), fig.add_subplot(gs[1, 1])]
    for ax, (run_dir, title) in zip(axes, runs):
        draw_run(ax, run_dir, title, poly_of)
    for ax in axes[len(runs):]:
        ax.set_visible(False)
    handles = [Line2D([], [], color=FWD, lw=2.5, label="ileri"), Line2D([], [], color=REV, lw=2.5, label="geri"),
               Line2D([], [], color=GOAL, lw=1.8, ls="--", label="hedef park yeri"),
               Line2D([], [], color=INK, marker="o", lw=0, label="başlangıç"),
               Patch(facecolor=OBST, edgecolor=OBST_EDGE, label="park etmiş araçlar / kaldırım")]
    fig.legend(handles=handles, loc="lower center", ncol=5, frameon=False, fontsize=12)
    fig.text(0.01, 0.985, f"Gazebo'da yalnızca LiDAR ile park: aracın ana hatları her {SPACING:g} m'de ve her vites "
             "değişiminde (soluk = önce, koyu = sonra; çizgi = arka aks izi)", fontsize=12.5, color=MUTED, va="top")
    fig.tight_layout(rect=(0, 0.05, 1, 0.96), h_pad=3.0)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, facecolor="white")
    print(f"-> {out}")
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out", type=Path)
    ap.add_argument("--run", nargs=2, action="append", metavar=("RUN_DIR", "TITLE"), required=True)
    args, _ = ap.parse_known_args(argv)
    return figure([(Path(d), t) for d, t in args.run[:3]], args.out)


if __name__ == "__main__":
    raise SystemExit(main())
